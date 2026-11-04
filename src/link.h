// link.h: a clocked serial link carried over the Crazyflie deck I2C lines (SDA/SCL).
//
// The transmitter (GAP8 on the AI-deck) bit-bangs SPI mode 0 timing on two open-drain
// lines: SCL is the clock, SDA is the data, and SDA changes only while SCL is low. The
// receiver (STM32F405) samples SDA on every SCL rising edge from an EXTI interrupt.
//
// Because SDA never falls while SCL is high, the link never forms an I2C START, so real
// I2C devices sharing the bus stay idle. Each frame ends with a deliberate I2C STOP,
// which resets those devices and clears the STM32 I2C peripheral's BUSY flag.
//
// Frame: sync 0xB5 0xC3 | len (1..32) | payload | CRC-16/CCITT-FALSE over len+payload,
// big-endian. There is no chip-select pin, so framing is in-band.
//
// No OS or vendor dependencies: the same code runs on the chips behind a thin HAL, or
// against the logic-level simulator in sim/.
#ifndef LINK_H
#define LINK_H

#include <stddef.h>
#include <stdint.h>

#define LINK_SYNC_HI 0xB5
#define LINK_SYNC_LO 0xC3
#define LINK_SYNC_WORD ((uint16_t)((LINK_SYNC_HI << 8) | LINK_SYNC_LO))
#define LINK_MAX_PAYLOAD 32
#define LINK_MAX_FRAME (2 + 1 + LINK_MAX_PAYLOAD + 2)

// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final xor.
uint16_t link_crc16(const uint8_t *p, size_t n);

// Builds a full frame (sync, len, payload, crc) into out. Returns the frame length in
// bytes, or 0 if len is out of range.
size_t link_frame_build(uint8_t *out, const uint8_t *payload, uint8_t len);

// ---------------------------------------------------------------- transmitter (GAP8)

typedef struct {
    // Line drivers. level 0 = drive the line low, 1 = release it to the pull-up.
    void (*set_scl)(void *ctx, int level);
    void (*set_sda)(void *ctx, int level);
    void *ctx;
    uint32_t t_setup_ns;  // SDA set, SCL still low, before the rising edge
    uint32_t t_high_ns;   // SCL released (high)
    uint32_t t_hold_ns;   // SCL low after the falling edge, before SDA changes
    uint32_t t_gap_ns;    // bus idle after the STOP, before the next frame may start
} link_tx_cfg_t;

typedef struct {
    link_tx_cfg_t cfg;
    uint8_t buf[LINK_MAX_FRAME];
    int nbytes;
    int bit;
    int state;
} link_tx_t;

void link_tx_init(link_tx_t *tx, const link_tx_cfg_t *cfg);

// Queues one frame. Returns 0 on success, -1 if a frame is in flight or len is invalid.
int link_tx_start(link_tx_t *tx, const uint8_t *payload, uint8_t len);

// Performs the next pin action and returns the ns to wait before calling again, or 0
// once the frame (including the post-STOP gap) is finished. Firmware calls this from a
// timer interrupt, or in a loop with a busy-wait delay.
uint32_t link_tx_step(link_tx_t *tx);

int link_tx_busy(const link_tx_t *tx);

// 1 while data bits are being clocked (from the first clock low to the last falling
// edge). Analysis only: the simulator uses it to draw a frame marker.
int link_tx_in_data(const link_tx_t *tx);

// ------------------------------------------------------------------ receiver (STM32)

typedef void (*link_rx_cb_t)(void *ctx, const uint8_t *payload, uint8_t len);

typedef struct {
    uint32_t idle_timeout_ns;
    link_rx_cb_t on_frame;
    void *ctx;

    int state;
    uint16_t hunt;        // sliding sync-word register
    int hunt_bits;
    uint8_t cur;
    int nbits;
    uint8_t len;
    int got;
    uint8_t buf[1 + LINK_MAX_PAYLOAD + 2];
    uint64_t last_edge_ns;
    int seen_edge;

    uint32_t frames_ok;
    uint32_t crc_errors;
    uint32_t len_errors;
    uint32_t timeouts;
} link_rx_t;

void link_rx_init(link_rx_t *rx, uint32_t idle_timeout_ns, link_rx_cb_t on_frame, void *ctx);

// Call on each SCL rising edge with the sampled SDA level and a timestamp.
void link_rx_clock(link_rx_t *rx, int sda, uint64_t now_ns);

#endif
