// link.c: see link.h for the protocol.
#include "link.h"

#include <string.h>

uint16_t link_crc16(const uint8_t *p, size_t n)
{
    uint16_t c = 0xFFFF;
    while (n--) {
        c ^= (uint16_t)((uint16_t)*p++ << 8);
        for (int i = 0; i < 8; i++)
            c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
    }
    return c;
}

size_t link_frame_build(uint8_t *out, const uint8_t *payload, uint8_t len)
{
    if (len == 0 || len > LINK_MAX_PAYLOAD)
        return 0;
    out[0] = LINK_SYNC_HI;
    out[1] = LINK_SYNC_LO;
    out[2] = len;
    memcpy(out + 3, payload, len);
    uint16_t crc = link_crc16(out + 2, (size_t)len + 1);
    out[3 + len] = (uint8_t)(crc >> 8);
    out[4 + len] = (uint8_t)crc;
    return (size_t)len + 5;
}

// ---------------------------------------------------------------- transmitter

enum {
    TX_IDLE,
    TX_START,       // pull SCL low (SDA is high): no START, since SCL falls first
    TX_SET,         // SCL low: put the next bit on SDA
    TX_RISE,        // release SCL: the receiver samples on this edge
    TX_FALL,        // pull SCL low again
    TX_END_SDA_LOW, // SCL low: pull SDA low so the STOP can be formed
    TX_END_SCL_HIGH,// release SCL (one trailing edge, sampled as 0, harmless)
    TX_STOP,        // release SDA while SCL is high: an I2C STOP
    TX_GAP,         // bus idle before the next frame
};

void link_tx_init(link_tx_t *tx, const link_tx_cfg_t *cfg)
{
    memset(tx, 0, sizeof *tx);
    tx->cfg = *cfg;
    tx->state = TX_IDLE;
}

int link_tx_start(link_tx_t *tx, const uint8_t *payload, uint8_t len)
{
    if (tx->state != TX_IDLE)
        return -1;
    size_t n = link_frame_build(tx->buf, payload, len);
    if (n == 0)
        return -1;
    tx->nbytes = (int)n;
    tx->bit = 0;
    tx->state = TX_START;
    return 0;
}

uint32_t link_tx_step(link_tx_t *tx)
{
    const link_tx_cfg_t *c = &tx->cfg;
    switch (tx->state) {
    case TX_START:
        c->set_scl(c->ctx, 0);
        tx->state = TX_SET;
        return c->t_hold_ns;
    case TX_SET: {
        int b = (tx->buf[tx->bit >> 3] >> (7 - (tx->bit & 7))) & 1;
        c->set_sda(c->ctx, b);
        tx->state = TX_RISE;
        return c->t_setup_ns;
    }
    case TX_RISE:
        c->set_scl(c->ctx, 1);
        tx->state = TX_FALL;
        return c->t_high_ns;
    case TX_FALL:
        c->set_scl(c->ctx, 0);
        tx->bit++;
        tx->state = (tx->bit < tx->nbytes * 8) ? TX_SET : TX_END_SDA_LOW;
        return c->t_hold_ns;
    case TX_END_SDA_LOW:
        c->set_sda(c->ctx, 0);
        tx->state = TX_END_SCL_HIGH;
        return c->t_setup_ns;
    case TX_END_SCL_HIGH:
        c->set_scl(c->ctx, 1);
        tx->state = TX_STOP;
        return c->t_high_ns;
    case TX_STOP:
        c->set_sda(c->ctx, 1);
        tx->state = TX_GAP;
        return c->t_gap_ns;
    case TX_GAP:
        tx->state = TX_IDLE;
        return 0;
    default:
        return 0;
    }
}

int link_tx_busy(const link_tx_t *tx)
{
    return tx->state != TX_IDLE;
}

int link_tx_in_data(const link_tx_t *tx)
{
    return tx->state == TX_SET || tx->state == TX_RISE || tx->state == TX_FALL;
}

// ------------------------------------------------------------------ receiver

enum { RX_HUNT, RX_LEN, RX_BODY };

void link_rx_init(link_rx_t *rx, uint32_t idle_timeout_ns, link_rx_cb_t on_frame, void *ctx)
{
    memset(rx, 0, sizeof *rx);
    rx->idle_timeout_ns = idle_timeout_ns;
    rx->on_frame = on_frame;
    rx->ctx = ctx;
    rx->state = RX_HUNT;
}

static void rx_reset(link_rx_t *rx)
{
    rx->state = RX_HUNT;
    rx->hunt = 0;
    rx->hunt_bits = 0;
    rx->cur = 0;
    rx->nbits = 0;
    rx->got = 0;
}

void link_rx_clock(link_rx_t *rx, int sda, uint64_t now_ns)
{
    if (rx->seen_edge && now_ns - rx->last_edge_ns > rx->idle_timeout_ns) {
        // The clock went quiet: whatever was in progress is dead.
        if (rx->state != RX_HUNT)
            rx->timeouts++;
        rx_reset(rx);
    }
    rx->seen_edge = 1;
    rx->last_edge_ns = now_ns;
    sda = sda ? 1 : 0;

    if (rx->state == RX_HUNT) {
        rx->hunt = (uint16_t)((rx->hunt << 1) | (uint16_t)sda);
        if (rx->hunt_bits < 16)
            rx->hunt_bits++;
        if (rx->hunt_bits == 16 && rx->hunt == LINK_SYNC_WORD) {
            rx->state = RX_LEN;
            rx->cur = 0;
            rx->nbits = 0;
            rx->got = 0;
        }
        return;
    }

    rx->cur = (uint8_t)((rx->cur << 1) | (uint8_t)sda);
    if (++rx->nbits < 8)
        return;
    uint8_t byte = rx->cur;
    rx->cur = 0;
    rx->nbits = 0;

    if (rx->state == RX_LEN) {
        if (byte == 0 || byte > LINK_MAX_PAYLOAD) {
            rx->len_errors++;
            rx_reset(rx);
            return;
        }
        rx->len = byte;
        rx->buf[0] = byte;
        rx->got = 1;
        rx->state = RX_BODY;
        return;
    }

    rx->buf[rx->got++] = byte;
    if (rx->got < 1 + rx->len + 2)
        return;
    uint16_t want = (uint16_t)((rx->buf[1 + rx->len] << 8) | rx->buf[2 + rx->len]);
    if (link_crc16(rx->buf, (size_t)rx->len + 1) == want) {
        rx->frames_ok++;
        if (rx->on_frame)
            rx->on_frame(rx->ctx, rx->buf + 1, rx->len);
    } else {
        rx->crc_errors++;
    }
    rx_reset(rx);
}
