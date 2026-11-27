# Host-side unit tests of the firmware logic (no MCU toolchain needed).
CC ?= gcc
CFLAGS ?= -std=c11 -O2 -Wall -Wextra -Werror -D_DEFAULT_SOURCE
SRC = common/sauvc_protocol.c thruster_hub/hub.c hydrophone/goertzel.c hydrophone/capture.c hydrophone/ook_rx.c \
      tests/test_host.c

test: build/test_host build/test_host_4ch
	./build/test_host
	./build/test_host_4ch

build/test_host_4ch: $(SRC)
	mkdir -p build
	$(CC) $(CFLAGS) -DCAP_CHANNELS=4 -o $@ $(SRC) -lm

build/test_host: $(SRC)
	mkdir -p build
	$(CC) $(CFLAGS) -o $@ $(SRC) -lm

clean:
	rm -rf build
.PHONY: test clean
