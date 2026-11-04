// sim.c: logic-level simulation of the Crazyflie deck I2C lines carrying the link in
// src/link.c, with a GAP8 transmitter, an STM32F405 receiver behind an EXTI interrupt,
// a bystander I2C monitor, fault injection and a VCD writer.
//
// Event-driven: time jumps to the next event. Resolution is 10 ns and every duration is
// a multiple of 10 ns, so VCD timestamps are exact.
//
// Modeling assumptions (not measurements):
//   - Open-drain lines with pull-ups. A line pulled low goes low at once; a released line
//     reads high after t_rise (default 300 ns, the I2C Fast-mode maximum rise time).
//   - STM32 EXTI: an SCL rising edge sets a single pending bit. A second edge while it is
//     still pending is lost. The ISR enters after an interrupt latency (models below),
//     never before the previous ISR body (300 ns) has finished, samples SDA at entry and
//     clears the pending bit.
//   - Latency models: ideal = 0; typical = 250 ns + U[0,500] ns; tail = typical plus, with
//     probability 0.001, an extra 5 us (an RTOS critical section or a higher-priority ISR).
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../src/link.h"

#define NS_INF INT64_MAX
#define PAYLOAD_LEN 12
#define MAX_FRAMES 65536

static int64_t r10(double ns)
{
    int64_t v = (int64_t)((ns + 5.0) / 10.0) * 10;
    return v < 10 ? 10 : v;
}

// ------------------------------------------------------------------ PRNG

typedef struct { uint64_t s; } rng_t;

static uint64_t rng_next(rng_t *r)
{
    r->s ^= r->s << 13;
    r->s ^= r->s >> 7;
    r->s ^= r->s << 17;
    return r->s;
}
static double rng_unit(rng_t *r) { return (double)(rng_next(r) >> 11) * (1.0 / 9007199254740992.0); }
static int rng_int(rng_t *r, int lo, int hi) { return lo + (int)(rng_next(r) % (uint64_t)(hi - lo + 1)); }

// ------------------------------------------------------------------ bus

enum { DRV_GAP8, DRV_NOISE, NDRV };

typedef struct {
    int scl_drv[NDRV], sda_drv[NDRV];
    int scl, sda;               // logic level every device reads
    int64_t scl_up_at, sda_up_at;
    int64_t t_rise;
} bus_t;

static void bus_init(bus_t *b, int64_t t_rise)
{
    memset(b, 0, sizeof *b);
    for (int i = 0; i < NDRV; i++)
        b->scl_drv[i] = b->sda_drv[i] = 1;
    b->scl = b->sda = 1;
    b->scl_up_at = b->sda_up_at = -1;
    b->t_rise = t_rise;
}

static void line_update(int *level, int64_t *up_at, int target, int64_t now, int64_t t_rise)
{
    if (!target) {
        *level = 0;
        *up_at = -1;
        return;
    }
    if (*level)
        return;
    if (*up_at < 0)
        *up_at = now + t_rise;
    if (now >= *up_at) {
        *level = 1;
        *up_at = -1;
    }
}

static void bus_update(bus_t *b, int64_t now)
{
    int scl = 1, sda = 1;
    for (int i = 0; i < NDRV; i++) {
        scl &= b->scl_drv[i];
        sda &= b->sda_drv[i];
    }
    line_update(&b->scl, &b->scl_up_at, scl, now, b->t_rise);
    line_update(&b->sda, &b->sda_up_at, sda, now, b->t_rise);
}

// ------------------------------------------------------------------ scenario

enum { LAT_IDEAL, LAT_TYPICAL, LAT_TAIL };
static const char *LAT_NAME[] = {"ideal", "typical", "tail"};

typedef struct {
    uint32_t bitrate;
    int64_t t_rise;
    int nframes;
    int lat;
    double p_flip1, p_burst, p_garbage;
    int neg_control;
    const char *vcd_path;
    const char *sent_path;
    uint64_t seed;
} scen_t;

typedef struct {
    int sent, sent_corrupted, sent_clean;
    int clean_delivered, corrupted_rejected, corrupted_accepted;
    int false_accepts, duplicates;
    uint32_t rx_ok, crc_errors, len_errors, timeouts;
    uint64_t edges, lost_edges;
    uint64_t starts, stops;
    int garbage_bursts, lost_after_garbage;
    double sim_ms, throughput_fps;
} result_t;

typedef struct {
    // shared
    int64_t now;
    bus_t bus;
    rng_t rng;
    const scen_t *sc;
    result_t *res;

    // GAP8 transmitter
    link_tx_t tx;
    int64_t tx_next;
    int64_t sda_delay;          // negative control: SDA writes land while SCL is high
    int64_t sda_due[2];
    int sda_val[2];

    // noise driver (garbage bursts)
    int n_state, n_bits, n_bit;
    uint8_t n_data[8];
    int64_t n_next;
    int64_t t_high, t_q;

    // STM32 receiver
    link_rx_t rx;
    int pending;
    int64_t entry_at, busy_until;

    // bookkeeping
    uint8_t (*clean)[PAYLOAD_LEN];
    uint8_t *corrupted;
    uint16_t *accepted;
    uint8_t *after_garbage;
    FILE *vcd;
    FILE *sent;
    int vcd_scl, vcd_sda, vcd_mark;
    int64_t vcd_t;
    int mark;
} sim_t;

static void hal_scl(void *ctx, int level)
{
    sim_t *s = ctx;
    s->bus.scl_drv[DRV_GAP8] = level;
}

static void hal_sda(void *ctx, int level)
{
    sim_t *s = ctx;
    if (!s->sda_delay) {
        s->bus.sda_drv[DRV_GAP8] = level;
        return;
    }
    for (int i = 0; i < 2; i++) {
        if (s->sda_due[i] < 0) {
            s->sda_due[i] = s->now + s->sda_delay;
            s->sda_val[i] = level;
            return;
        }
    }
    // Both slots taken cannot happen at the delays used; apply at once if it does.
    s->bus.sda_drv[DRV_GAP8] = level;
}

static void on_frame(void *ctx, const uint8_t *p, uint8_t len)
{
    sim_t *s = ctx;
    if (len != PAYLOAD_LEN) {
        s->res->false_accepts++;
        return;
    }
    int seq = (p[0] << 8) | p[1];
    if (seq >= s->res->sent || memcmp(s->clean[seq], p, PAYLOAD_LEN) != 0) {
        s->res->false_accepts++;
        return;
    }
    if (s->accepted[seq]++)
        s->res->duplicates++;
}

static int64_t draw_latency(sim_t *s)
{
    if (s->sc->lat == LAT_IDEAL)
        return 0;
    int64_t l = 250 + 10 * rng_int(&s->rng, 0, 50);
    if (s->sc->lat == LAT_TAIL && rng_unit(&s->rng) < 0.001)
        l += 5000;
    return l;
}

static void vcd_emit(sim_t *s)
{
    if (!s->vcd)
        return;
    if (s->bus.scl == s->vcd_scl && s->bus.sda == s->vcd_sda && s->mark == s->vcd_mark)
        return;
    if (s->now != s->vcd_t) {
        fprintf(s->vcd, "#%" PRId64 "\n", s->now / 10);
        s->vcd_t = s->now;
    }
    if (s->bus.scl != s->vcd_scl)
        fprintf(s->vcd, "%d!\n", s->bus.scl);
    if (s->bus.sda != s->vcd_sda)
        fprintf(s->vcd, "%d\"\n", s->bus.sda);
    if (s->mark != s->vcd_mark)
        fprintf(s->vcd, "%d#\n", s->mark);
    s->vcd_scl = s->bus.scl;
    s->vcd_sda = s->bus.sda;
    s->vcd_mark = s->mark;
}

static void vcd_open(sim_t *s, const char *path)
{
    s->vcd = fopen(path, "w");
    if (!s->vcd) {
        perror(path);
        exit(1);
    }
    fprintf(s->vcd,
            "$comment AI-deck to Crazyflie link over the deck I2C lines (simulation). "
            "scl and sda are the physical lines. frame_n is an analysis-only marker, NOT a wire: "
            "low while data bits are clocked, used only to give an SPI decoder byte alignment. $end\n"
            "$timescale 10ns $end\n$scope module deck $end\n"
            "$var wire 1 ! scl $end\n$var wire 1 \" sda $end\n$var wire 1 # frame_n $end\n"
            "$upscope $end\n$enddefinitions $end\n#0\n1!\n1\"\n1#\n");
    s->vcd_scl = s->vcd_sda = s->vcd_mark = 1;
}

// Noise driver: clocks random bits SPI-style (data changes only with the clock low).
enum { N_IDLE, N_LOW, N_SET, N_RISE, N_FALL, N_REL_SDA, N_REL_SCL };

static void noise_start(sim_t *s)
{
    s->n_bits = rng_int(&s->rng, 8, 64);
    for (int i = 0; i < 8; i++)
        s->n_data[i] = (uint8_t)rng_next(&s->rng);
    s->n_bit = 0;
    s->n_state = N_LOW;
    s->n_next = s->now;
}

static void noise_step(sim_t *s)
{
    bus_t *b = &s->bus;
    switch (s->n_state) {
    case N_LOW:
        b->scl_drv[DRV_NOISE] = 0;
        s->n_state = N_SET;
        s->n_next = s->now + s->t_q;
        break;
    case N_SET:
        b->sda_drv[DRV_NOISE] = (s->n_data[s->n_bit >> 3] >> (7 - (s->n_bit & 7))) & 1;
        s->n_state = N_RISE;
        s->n_next = s->now + s->t_q;
        break;
    case N_RISE:
        b->scl_drv[DRV_NOISE] = 1;
        s->n_state = N_FALL;
        s->n_next = s->now + s->t_high;
        break;
    case N_FALL:
        b->scl_drv[DRV_NOISE] = 0;
        s->n_bit++;
        s->n_state = (s->n_bit < s->n_bits) ? N_SET : N_REL_SDA;
        s->n_next = s->now + s->t_q;
        break;
    case N_REL_SDA:
        b->sda_drv[DRV_NOISE] = 1;
        s->n_state = N_REL_SCL;
        s->n_next = s->now + s->t_q;
        break;
    case N_REL_SCL:
        b->scl_drv[DRV_NOISE] = 1;
        s->n_state = N_IDLE;
        s->n_next = NS_INF;
        break;
    default:
        s->n_next = NS_INF;
    }
}

static void make_payload(sim_t *s, int seq, uint8_t *p)
{
    uint16_t x = (uint16_t)rng_int(&s->rng, 0, 319), y = (uint16_t)rng_int(&s->rng, 0, 319);
    uint16_t w = (uint16_t)rng_int(&s->rng, 4, 160), h = (uint16_t)rng_int(&s->rng, 4, 160);
    p[0] = (uint8_t)(seq >> 8);
    p[1] = (uint8_t)seq;
    p[2] = (uint8_t)rng_int(&s->rng, 0, 79);   // COCO class id
    p[3] = (uint8_t)rng_int(&s->rng, 0, 255);  // confidence, 0..255
    p[4] = (uint8_t)(x >> 8); p[5] = (uint8_t)x;
    p[6] = (uint8_t)(y >> 8); p[7] = (uint8_t)y;
    p[8] = (uint8_t)(w >> 8); p[9] = (uint8_t)w;
    p[10] = (uint8_t)(h >> 8); p[11] = (uint8_t)h;
}

static void flip(uint8_t *buf, int bit) { buf[bit >> 3] ^= (uint8_t)(0x80 >> (bit & 7)); }

// Starts the next frame (or a garbage burst first). Returns 0 when nothing is left.
static int tx_begin(sim_t *s, int *garbage_pending)
{
    result_t *r = s->res;
    if (r->sent >= s->sc->nframes)
        return 0;
    if (!*garbage_pending && s->sc->p_garbage > 0 && rng_unit(&s->rng) < s->sc->p_garbage) {
        *garbage_pending = 1;
        r->garbage_bursts++;
        noise_start(s);
        return 1;
    }
    int seq = r->sent;
    uint8_t p[PAYLOAD_LEN];
    make_payload(s, seq, p);
    memcpy(s->clean[seq], p, PAYLOAD_LEN);
    if (link_tx_start(&s->tx, p, PAYLOAD_LEN) != 0) {
        fprintf(stderr, "tx_start failed\n");
        exit(1);
    }
    int nbits = s->tx.nbytes * 8;
    double u = rng_unit(&s->rng);
    if (u < s->sc->p_flip1) {
        flip(s->tx.buf, rng_int(&s->rng, 0, nbits - 1));
        s->corrupted[seq] = 1;
    } else if (u < s->sc->p_flip1 + s->sc->p_burst) {
        int L = rng_int(&s->rng, 3, 8);
        int at = rng_int(&s->rng, 0, nbits - L);
        for (int i = 0; i < L; i++)
            flip(s->tx.buf, at + i);
        s->corrupted[seq] = 1;
    }
    if (*garbage_pending) {
        s->after_garbage[seq] = 1;
        *garbage_pending = 0;
    }
    if (s->sent) {
        fprintf(s->sent, "%s\"", r->sent ? ",\n  " : "  ");
        for (int i = 0; i < s->tx.nbytes; i++)
            fprintf(s->sent, "%02x", s->tx.buf[i]);
        fputc('"', s->sent);
    }
    r->sent++;
    if (s->corrupted[seq])
        r->sent_corrupted++;
    else
        r->sent_clean++;
    return 1;
}

static void run(const scen_t *sc, result_t *res)
{
    sim_t *s = calloc(1, sizeof *s);
    memset(res, 0, sizeof *res);
    s->sc = sc;
    s->res = res;
    s->rng.s = sc->seed ? sc->seed : 0x9E3779B97F4A7C15ull;
    bus_init(&s->bus, sc->t_rise);
    s->clean = calloc(MAX_FRAMES, PAYLOAD_LEN);
    s->corrupted = calloc(MAX_FRAMES, 1);
    s->accepted = calloc(MAX_FRAMES, sizeof(uint16_t));
    s->after_garbage = calloc(MAX_FRAMES, 1);

    double t_bit = 1e9 / sc->bitrate;
    s->t_high = r10(t_bit / 2);
    s->t_q = r10(t_bit / 4);
    int64_t idle_timeout = r10(2 * t_bit) + 10000;
    link_tx_cfg_t cfg = {
        .set_scl = hal_scl, .set_sda = hal_sda, .ctx = s,
        .t_setup_ns = (uint32_t)s->t_q, .t_high_ns = (uint32_t)s->t_high,
        .t_hold_ns = (uint32_t)s->t_q,
        // Idle longer than the receiver timeout, so every frame starts from a clean hunt.
        .t_gap_ns = (uint32_t)(idle_timeout + r10(2 * t_bit)),
    };
    link_tx_init(&s->tx, &cfg);
    link_rx_init(&s->rx, (uint32_t)idle_timeout, on_frame, s);
    s->sda_due[0] = s->sda_due[1] = -1;
    if (sc->neg_control)
        s->sda_delay = s->t_q + s->t_high / 2;  // lands mid-way through SCL high
    s->n_state = N_IDLE;
    s->n_next = NS_INF;
    s->mark = 1;

    if (sc->vcd_path)
        vcd_open(s, sc->vcd_path);
    if (sc->sent_path) {
        s->sent = fopen(sc->sent_path, "w");
        if (!s->sent) {
            perror(sc->sent_path);
            exit(1);
        }
        fprintf(s->sent, "{\"bitrate\": %u, \"idle_timeout_ns\": %" PRId64 ", \"frames\": [\n",
                sc->bitrate, idle_timeout);
    }

    int garbage_pending = 0;
    int done = 0;
    s->tx_next = 1000;
    int prev_scl = 1, prev_sda = 1;

    while (!done) {
        // Next event time.
        int64_t t = s->tx_next;
        if (s->n_next < t) t = s->n_next;
        if (s->bus.scl_up_at >= 0 && s->bus.scl_up_at < t) t = s->bus.scl_up_at;
        if (s->bus.sda_up_at >= 0 && s->bus.sda_up_at < t) t = s->bus.sda_up_at;
        if (s->pending && s->entry_at < t) t = s->entry_at;
        for (int i = 0; i < 2; i++)
            if (s->sda_due[i] >= 0 && s->sda_due[i] < t) t = s->sda_due[i];
        if (t == NS_INF)
            break;
        if (t > s->now)
            s->now = t;

        // 1. Drivers act.
        for (int i = 0; i < 2; i++) {
            if (s->sda_due[i] >= 0 && s->now >= s->sda_due[i]) {
                s->bus.sda_drv[DRV_GAP8] = s->sda_val[i];
                s->sda_due[i] = -1;
            }
        }
        if (s->n_state != N_IDLE && s->now >= s->n_next) {
            noise_step(s);
            if (s->n_state == N_IDLE)
                s->tx_next = s->now + cfg.t_gap_ns;  // quiet bus before the frame
        }
        if (s->now >= s->tx_next) {
            if (link_tx_busy(&s->tx)) {
                uint32_t d = link_tx_step(&s->tx);
                s->tx_next = d ? s->now + d : s->now;
            } else if (s->n_state == N_IDLE) {
                if (tx_begin(s, &garbage_pending)) {
                    if (s->n_state == N_IDLE) {
                        uint32_t d = link_tx_step(&s->tx);
                        s->tx_next = s->now + d;
                    } else {
                        s->tx_next = NS_INF;  // resumes when the burst ends
                    }
                } else {
                    s->tx_next = NS_INF;
                }
            } else {
                s->tx_next = NS_INF;
            }
        }
        s->mark = !link_tx_in_data(&s->tx);

        // 2. Lines settle.
        bus_update(&s->bus, s->now);

        // 3. Bystander I2C monitor and the EXTI edge detector.
        if (prev_scl && s->bus.scl && prev_sda != s->bus.sda) {
            if (s->bus.sda)
                res->stops++;
            else
                res->starts++;
        }
        if (!prev_scl && s->bus.scl) {
            res->edges++;
            if (s->pending) {
                res->lost_edges++;
            } else {
                s->pending = 1;
                int64_t e = s->now + draw_latency(s);
                s->entry_at = e > s->busy_until ? e : s->busy_until;
            }
        }
        prev_scl = s->bus.scl;
        prev_sda = s->bus.sda;

        // 4. The STM32 ISR runs.
        if (s->pending && s->now >= s->entry_at) {
            link_rx_clock(&s->rx, s->bus.sda, (uint64_t)s->now);
            s->pending = 0;
            s->busy_until = s->now + 300;
        }
        vcd_emit(s);

        if (s->tx_next == NS_INF && !link_tx_busy(&s->tx) && s->n_state == N_IDLE &&
            res->sent >= sc->nframes && !s->pending && s->bus.scl_up_at < 0 && s->bus.sda_up_at < 0 &&
            s->sda_due[0] < 0 && s->sda_due[1] < 0)
            done = 1;
    }

    for (int i = 0; i < res->sent; i++) {
        if (s->corrupted[i]) {
            if (s->accepted[i])
                res->corrupted_accepted++;
            else
                res->corrupted_rejected++;
        } else if (s->accepted[i]) {
            res->clean_delivered++;
        }
        if (s->after_garbage[i] && !s->corrupted[i] && !s->accepted[i])
            res->lost_after_garbage++;
    }
    res->rx_ok = s->rx.frames_ok;
    res->crc_errors = s->rx.crc_errors;
    res->len_errors = s->rx.len_errors;
    res->timeouts = s->rx.timeouts;
    res->sim_ms = (double)s->now / 1e6;
    res->throughput_fps = res->sim_ms > 0 ? res->clean_delivered / (res->sim_ms / 1000.0) : 0;

    if (s->vcd) {
        fprintf(s->vcd, "#%" PRId64 "\n", s->now / 10 + 100);
        fclose(s->vcd);
    }
    if (s->sent) {
        fprintf(s->sent, "\n]}\n");
        fclose(s->sent);
    }
    free(s->clean);
    free(s->corrupted);
    free(s->accepted);
    free(s->after_garbage);
    free(s);
}

// ------------------------------------------------------------------ reporting

static void json_result(FILE *f, const scen_t *sc, const result_t *r)
{
    fprintf(f,
            "{\"bitrate\": %u, \"latency\": \"%s\", \"t_rise_ns\": %" PRId64 ", \"neg_control\": %d, "
            "\"sent\": %d, \"sent_clean\": %d, \"sent_corrupted\": %d, \"clean_delivered\": %d, "
            "\"corrupted_rejected\": %d, \"corrupted_accepted\": %d, \"false_accepts\": %d, "
            "\"duplicates\": %d, \"rx_ok\": %u, \"crc_errors\": %u, \"len_errors\": %u, "
            "\"timeouts\": %u, \"edges\": %" PRIu64 ", \"lost_edges\": %" PRIu64 ", "
            "\"starts\": %" PRIu64 ", \"stops\": %" PRIu64 ", \"garbage_bursts\": %d, "
            "\"lost_after_garbage\": %d, \"sim_ms\": %.3f, \"throughput_fps\": %.1f}",
            sc->bitrate, LAT_NAME[sc->lat], sc->t_rise, sc->neg_control, r->sent, r->sent_clean,
            r->sent_corrupted, r->clean_delivered, r->corrupted_rejected, r->corrupted_accepted,
            r->false_accepts, r->duplicates, r->rx_ok, r->crc_errors, r->len_errors, r->timeouts,
            r->edges, r->lost_edges, r->starts, r->stops, r->garbage_bursts, r->lost_after_garbage,
            r->sim_ms, r->throughput_fps);
}

static scen_t base(uint32_t bitrate, int lat, int nframes)
{
    scen_t sc = {.bitrate = bitrate, .t_rise = 300, .nframes = nframes, .lat = lat, .seed = 0};
    sc.seed = 0x1234567ull * bitrate + (uint64_t)lat * 7919 + 1;
    return sc;
}

static int do_capture(const char *out, FILE *j)
{
    char vcd[512], sent[512], neg[512], negsent[512];
    snprintf(vcd, sizeof vcd, "%s/capture.vcd", out);
    snprintf(sent, sizeof sent, "%s/sent.json", out);
    snprintf(neg, sizeof neg, "%s/negative.vcd", out);
    snprintf(negsent, sizeof negsent, "%s/negative_sent.json", out);

    scen_t sc = base(250000, LAT_TYPICAL, 200);
    sc.vcd_path = vcd;
    sc.sent_path = sent;
    result_t r;
    run(&sc, &r);
    printf("capture: 200 frames at 250 kHz, typical latency\n");
    printf("  C receiver: %d/%d delivered, crc_errors %u, lost_edges %" PRIu64 "\n",
           r.clean_delivered, r.sent, r.crc_errors, r.lost_edges);
    printf("  bystander monitor: STARTs %" PRIu64 ", STOPs %" PRIu64 " (frames %d)\n",
           r.starts, r.stops, r.sent);
    fprintf(j, "\"capture\": ");
    json_result(j, &sc, &r);

    scen_t nc = base(250000, LAT_TYPICAL, 50);
    nc.neg_control = 1;
    nc.vcd_path = neg;
    nc.sent_path = negsent;
    result_t rn;
    run(&nc, &rn);
    printf("negative control (SDA changes while SCL is high), 50 frames\n");
    printf("  C receiver: %d/%d delivered, crc_errors %u, len_errors %u\n",
           rn.clean_delivered, rn.sent, rn.crc_errors, rn.len_errors);
    printf("  bystander monitor: STARTs %" PRIu64 ", STOPs %" PRIu64 "\n", rn.starts, rn.stops);
    fprintf(j, ",\n\"negative_control\": ");
    json_result(j, &nc, &rn);

    int ok = r.clean_delivered == r.sent && r.false_accepts == 0 && r.starts == 0 &&
             r.stops == (uint64_t)r.sent;
    int neg_red = rn.starts > 0 && rn.clean_delivered < rn.sent;
    printf("  G1/G2 (C side): %s; G4 negative control red: %s\n", ok ? "PASS" : "FAIL",
           neg_red ? "PASS" : "FAIL");
    return ok && neg_red;
}

static int do_sweep(FILE *j)
{
    static const uint32_t rates[] = {50000, 100000, 200000, 250000, 400000,
                                     500000, 750000, 1000000, 1500000, 2000000};
    const int nr = (int)(sizeof rates / sizeof rates[0]);
    uint32_t best[3] = {0, 0, 0};
    int red_seen[3] = {0, 0, 0};
    fprintf(j, "\"sweep\": [\n");
    printf("sweep: 2000 frames per cell; delivered/sent, crc errors, lost edges, STARTs\n");
    printf("  %-9s %-28s %-28s %-28s\n", "bitrate", "ideal", "typical", "tail");
    for (int i = 0; i < nr; i++) {
        printf("  %-9u", rates[i]);
        for (int l = 0; l < 3; l++) {
            scen_t sc = base(rates[i], l, 2000);
            result_t r;
            run(&sc, &r);
            int green = r.clean_delivered == r.sent && r.starts == 0 && r.false_accepts == 0;
            if (green && !red_seen[l])
                best[l] = rates[i];
            if (!green)
                red_seen[l] = 1;
            char cell[64];
            snprintf(cell, sizeof cell, "%d/%d c%u l%" PRIu64 " s%" PRIu64 "%s", r.clean_delivered,
                     r.sent, r.crc_errors, r.lost_edges, r.starts, green ? "" : " RED");
            printf(" %-28s", cell);
            fprintf(j, "%s  ", (i || l) ? ",\n" : "");
            json_result(j, &sc, &r);
        }
        printf("\n");
    }
    fprintf(j, "\n],\n\"sweep_max_green_bitrate\": {\"ideal\": %u, \"typical\": %u, \"tail\": %u}",
            best[0], best[1], best[2]);
    printf("  highest bitrate green at every rate up to it: ideal %u, typical %u, tail %u\n",
           best[0], best[1], best[2]);
    int g5 = red_seen[0] && red_seen[1] && red_seen[2];
    printf("  G5 red region reachable for every latency model: %s\n", g5 ? "PASS" : "FAIL");
    return g5;
}

static int do_fault(FILE *j)
{
    scen_t sc = base(250000, LAT_TYPICAL, 20000);
    sc.p_flip1 = 0.30;
    sc.p_burst = 0.10;
    sc.p_garbage = 0.05;
    result_t r;
    run(&sc, &r);
    printf("fault: 20000 frames at 250 kHz, typical latency\n");
    printf("  clean %d -> delivered %d; corrupted %d -> rejected %d, accepted %d\n", r.sent_clean,
           r.clean_delivered, r.sent_corrupted, r.corrupted_rejected, r.corrupted_accepted);
    printf("  false accepts %d, duplicates %d; crc_errors %u, len_errors %u, timeouts %u\n",
           r.false_accepts, r.duplicates, r.crc_errors, r.len_errors, r.timeouts);
    printf("  garbage bursts %d, clean frames lost right after a burst %d\n", r.garbage_bursts,
           r.lost_after_garbage);
    fprintf(j, "\"fault\": ");
    json_result(j, &sc, &r);
    int ok = r.false_accepts == 0 && r.corrupted_accepted == 0 &&
             r.corrupted_rejected == r.sent_corrupted && r.clean_delivered == r.sent_clean &&
             r.lost_after_garbage == 0;
    printf("  G3: %s\n", ok ? "PASS" : "FAIL");
    return ok;
}

int main(int argc, char **argv)
{
    // CRC check value for CRC-16/CCITT-FALSE.
    if (link_crc16((const uint8_t *)"123456789", 9) != 0x29B1) {
        fprintf(stderr, "CRC self-test failed: 0x%04X\n", link_crc16((const uint8_t *)"123456789", 9));
        return 2;
    }
    if (argc < 3) {
        fprintf(stderr, "usage: %s capture|sweep|fault|all <outdir>\n", argv[0]);
        return 2;
    }
    const char *what = argv[1], *out = argv[2];
    char path[512];
    snprintf(path, sizeof path, "%s/results.json", out);
    FILE *j = fopen(path, "w");
    if (!j) {
        perror(path);
        return 1;
    }
    fprintf(j, "{\n\"crc_selftest\": \"0x29B1 ok\",\n");
    int all = strcmp(what, "all") == 0, ok = 1, first = 1;
    if (all || !strcmp(what, "capture")) {
        ok &= do_capture(out, j);
        first = 0;
    }
    if (all || !strcmp(what, "sweep")) {
        if (!first) fprintf(j, ",\n");
        ok &= do_sweep(j);
        first = 0;
    }
    if (all || !strcmp(what, "fault")) {
        if (!first) fprintf(j, ",\n");
        ok &= do_fault(j);
    }
    fprintf(j, "\n}\n");
    fclose(j);
    printf("C-side gates: %s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
