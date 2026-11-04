CC ?= cc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra -Werror

build/sim: src/link.c src/link.h sim/sim.c
	@mkdir -p build
	$(CC) $(CFLAGS) -o $@ src/link.c sim/sim.c

run: build/sim
	@mkdir -p out
	./build/sim all out

check: run
	python3 tools/decode_vcd.py out/capture.vcd out/sent.json
	python3 tools/decode_vcd.py --negative out/negative.vcd out/negative_sent.json
	./tools/sigrok_check.sh out

clean:
	rm -rf build out/*.vcd out/*.json

.PHONY: run check clean
