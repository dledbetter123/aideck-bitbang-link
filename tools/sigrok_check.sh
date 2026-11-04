#!/usr/bin/env bash
# Third-party check with sigrok-cli (libsigrokdecode's SPI and I2C decoders).
#   capture.vcd:  SPI decode (clk=scl, mosi=sda, cs=frame_n analysis marker, mode 0) must
#                 equal the concatenated sent frames byte for byte; the I2C decoder must
#                 stay idle for the whole capture (zero annotations of any kind).
#                 sigrok's I2C decoder only looks for a START while idle and never reports
#                 a STOP that has no START before it (decoders/i2c/pd.py, state
#                 'FIND START'), which is how a real bystander I2C device behaves too. The
#                 one-STOP-per-frame count is checked by the C and Python monitors.
#   negative.vcd: the I2C decoder must find STARTs (the broken timing wakes I2C devices).
set -euo pipefail
out=${1:-out}
command -v sigrok-cli >/dev/null || { echo "sigrok-cli not installed (brew install sigrok-cli)"; exit 2; }

spi_bytes() {
    sigrok-cli -I vcd -i "$1" -P spi:clk=scl:mosi=sda:cs=frame_n:cpol=0:cpha=0:bitorder=msb-first:wordsize=8 \
        -A spi=mosi-data 2>/dev/null | awk '{print tolower($2)}' | tr -d '\n'
}
i2c_count() {  # $1 file, $2 annotation class
    sigrok-cli -I vcd -i "$1" -P i2c:scl=scl:sda=sda -A "i2c=$2" 2>/dev/null | grep -c . || true
}

got=$(spi_bytes "$out/capture.vcd")
want=$(python3 -c "import json,sys; print(''.join(json.load(open(sys.argv[1]))['frames']))" "$out/sent.json")
nframes=$(python3 -c "import json,sys; print(len(json.load(open(sys.argv[1]))['frames']))" "$out/sent.json")
starts=$(i2c_count "$out/capture.vcd" start)
any_ann=$(sigrok-cli -I vcd -i "$out/capture.vcd" -P i2c:scl=scl:sda=sda 2>/dev/null | grep -c . || true)
neg_starts=$(i2c_count "$out/negative.vcd" start)

echo "sigrok SPI decode: $(( ${#got} / 2 )) bytes, sent $(( ${#want} / 2 )) bytes, identical: $([ "$got" = "$want" ] && echo yes || echo no)"
echo "sigrok I2C decode (capture): STARTs $starts, annotations of any kind $any_ann (frames $nframes)"
echo "sigrok I2C decode (negative control): STARTs $neg_starts"

rc=0
if [ "$got" = "$want" ]; then echo "  G1 (sigrok): PASS"; else echo "  G1 (sigrok): FAIL"; rc=1; fi
if [ "$starts" -eq 0 ] && [ "$any_ann" -eq 0 ]; then echo "  G2 (sigrok): PASS"; else echo "  G2 (sigrok): FAIL"; rc=1; fi
if [ "$neg_starts" -gt 0 ]; then echo "  G4 (sigrok): PASS"; else echo "  G4 (sigrok): FAIL"; rc=1; fi
exit $rc
