# AI-deck to Crazyflie link over the deck I2C lines (simulation)

This repo re-creates, in simulation, a link David built in 2021-22 on the Bitcraze AI-deck.
In that project the Crazyflie had run out of free serial ports, so a custom clocked serial
protocol was carried over the deck's I2C lines instead. The original firmware was not
recovered. Everything here was written in November 2026 to show that the technique works
and to measure its limits. It is not the original code.

## Wiring it assumes

```
GAP8 (AI-deck)                 deck connector            STM32F405 (Crazyflie)
spare I2C pads, used as GPIO   SDA  ------------------   PB7  (input)
                               SCL  ------------------   PB6  (input, EXTI rising edge)
open-drain drive, pull-ups on the bus, shared with the Crazyflie's real I2C devices
```

- The AI-deck schematic routes two spare GAP8 I2C pads (`SPARE_I2C_SDA`, `SPARE_I2C_SCL`)
  to the deck connector's SDA/SCL. The GAP8's main I2C goes to the camera.
- On the STM32F405 the deck SDA/SCL pins are PB7/PB6. Those pins have no SPI alternate
  function (they offer I2C1, USART1, TIM4, CAN2), so the receiver is software: an EXTI
  interrupt on PB6 rising edges that reads PB7.
- There is no spare pin from the GAP8 to the Crazyflie for a chip select, so framing is
  in-band.

## Protocol

- **Timing:** SPI mode 0 on the two lines. SCL is the clock, SDA is the data, MSB first.
  SDA changes only while SCL is low; the receiver samples SDA on each SCL rising edge.
- **Invisible to I2C devices:** an I2C device only wakes up on a START, which is SDA
  falling while SCL is high. This protocol never makes one, so the EEPROM and any I2C
  sensors on the same two wires stay idle.
- **Frame end:** after the last bit (SCL low) the transmitter pulls SDA low, releases SCL,
  then releases SDA while SCL is high. That is a deliberate I2C STOP. A STOP only resets
  I2C devices. It also clears the STM32 I2C peripheral's BUSY flag, which is set when SDA
  or SCL goes low and cleared only by a STOP (RM0090). So the STM32's own I2C hardware sees
  the bus as busy during a frame and free after it. The trailing clock edge is sampled as a
  0 by a receiver that is already back to hunting for a sync word, so it is harmless.
- **Frame:** `B5 C3 | len (1..32) | payload | CRC-16/CCITT-FALSE` over len and payload,
  big-endian. The CRC is poly 0x1021, init 0xFFFF, check value 0x29B1.
- **Receiver:** a sliding 16-bit hunt for the sync word, then length, body and CRC. If no
  clock edge arrives for 2 bit times plus 10 us, it goes back to hunting.
- **Payload in the tests:** a YOLO-style detection record of 12 bytes: seq, class,
  confidence, x, y, w, h. With the 5 framing bytes, a frame is 17 bytes, or 136 bits.

`src/link.c` has no OS or vendor dependencies. The transmitter is a step state machine:
`link_tx_step()` performs the next pin action and returns how long to wait, so firmware can
drive it from a timer interrupt or a delay loop. The receiver is one call per clock edge,
`link_rx_clock()`. On hardware, only the two pin-write callbacks and the EXTI handler change.

## Simulation assumptions (not measurements)

- **Lines:** a line pulled low goes low at once. A released line reads high after 300 ns,
  the I2C Fast-mode maximum rise time. The real Crazyflie pull-ups were not measured.
- **STM32 interrupts:**
  - An SCL rising edge sets one pending bit. A second edge while it is still pending is
    lost.
  - The ISR samples SDA when it enters, and its body takes 300 ns.
  - Entry latency comes from three models:

    | Model | Latency |
    |---|---|
    | ideal | 0 |
    | typical | 250 ns + U[0, 500] ns |
    | tail | typical, plus an extra 5 us with probability 0.001 (an RTOS critical section or a higher-priority ISR) |

- **Bit timing:** the transmitter holds SCL high for half a bit time, and sets up SDA for a
  quarter bit time before each rising edge.

## How to run

```
brew install sigrok-cli   # only needed for the third-party check
make check                # builds, runs every scenario, then the Python and sigrok checks
```

`build/sim capture|sweep|fault|all out` runs the scenarios on their own. Results are written
to `out/results.json`. The capture writes `out/capture.vcd` and `out/negative.vcd`, which
open in PulseView. In the VCD, `frame_n` is an analysis-only marker, not a wire. It is low
while data bits are clocked, and exists only to give sigrok's SPI decoder byte alignment.

## Checks

Three independent readers look at the same wire:

1. **The C receiver,** running under the interrupt-latency model.
2. **`tools/decode_vcd.py`:** pure Python with its own VCD parser, ideal edge sampler, CRC
   and sync hunt. It shares no code with the C side.
3. **`tools/sigrok_check.sh`:** sigrok's SPI and I2C protocol decoders from
   libsigrokdecode 0.5.3.

**Negative control:** the simulator can delay the GAP8's SDA writes so they land while SCL is
high, the way broken firmware would. The bystander checks must go red on it.

## Results

All gates pass (`make check` exits 0).

**Capture: 200 frames at 250 kHz, typical latency**

| Check | Result |
|---|---|
| C receiver | 200/200 frames byte-exact, 0 CRC errors, 0 lost edges |
| Python decoder | 200/200 frames byte-exact with the sent bytes, in order |
| sigrok SPI decoder | 3400 of 3400 bytes identical to the sent stream |
| I2C STARTs (C monitor / Python / sigrok) | 0 / 0 / 0 |
| I2C STOPs (C monitor / Python) | 200 / 200, one per frame |
| sigrok I2C decoder | stayed idle for the whole capture: 0 annotations of any kind |
| Throughput | about 1,740 detection frames per second |

sigrok's I2C decoder, like a real I2C device, only looks for a START while idle and does not
report a STOP that has no START before it (`decoders/i2c/pd.py`). So it never reports the
frame-end STOPs. They are counted by the C and Python monitors instead.

**Negative control: SDA changes while SCL is high, 50 frames**

| Check | Result |
|---|---|
| C receiver | 3/50 frames delivered, 21 CRC errors |
| I2C STARTs (C monitor / Python / sigrok) | 1223 / 1223 / 361 |
| sigrok I2C decoder | 517 address phases across 63 distinct addresses (real devices on the bus would be addressed) |

The ideal Python sampler still decodes all 50 frames. That is expected: it reads SDA exactly
at each rising edge, before the late write lands. A receiver with real interrupt latency
cannot do that, and the bus breaks the I2C rules either way. sigrok counts fewer STARTs
because, once it is inside a transaction, it reads later ones as data, repeated STARTs or
STOPs.

**Bitrate sweep: 2000 frames per cell, frames delivered out of 2000**

| Bitrate | ideal | typical | tail |
|---|---|---|---|
| 50 kHz | 2000 | 2000 | 2000 |
| 100 kHz | 2000 | 2000 | 2000 |
| 200 kHz | 2000 | 2000 | 1741 (277 lost edges) |
| 250 kHz | 2000 | 2000 | 1723 |
| 400 kHz | 2000 | 2000 | 1762 |
| 500 kHz | 2000 | 2000 | 1757 |
| 750 kHz | 2000 | 82 | 70 |
| 1 MHz | 2000 | 0 | 0 |
| 1.5 MHz | 2000 | 0 (ISR overrun) | 0 |
| 2 MHz | 0 (SCL never reaches high) | 0 | 0 |

There were 0 STARTs in every cell. The highest bitrate that was clean at that rate and every
rate below it:

| Latency model | Highest clean bitrate |
|---|---|
| ideal | 1.5 MHz, limited by the 300 ns rise time |
| typical | 500 kHz, limited by interrupt latency |
| tail | 100 kHz, limited by the 5 us stalls |

Even 100 kHz carries about 700 detection frames per second, far more than the camera's
frame rate.

**Fault injection: 20000 frames at 250 kHz, typical latency**

- 30% of frames had one bit flipped and 10% had a 3 to 8 bit burst flipped, after the CRC was
  computed.
- Before 5% of frames, a garbage burst of 8 to 64 random bits was clocked onto the bus.

| Metric | Result |
|---|---|
| Clean frames | 11964 sent, 11964 delivered |
| Corrupted frames | 8036 sent, 8036 rejected, 0 accepted |
| False accepts | 0 |
| Receiver errors | 6688 CRC errors, 165 length rejects, 186 timeouts |
| Garbage bursts | 1011, with 0 clean frames lost right after one |

## What this does not show

- It runs no code on real silicon, and the latency and rise-time numbers are assumptions.
- It does not model a second I2C master using the bus at the same moment as a frame.
- It does not model the GAP8 side's own timing jitter.
- The original 2021-22 firmware was not recovered.
