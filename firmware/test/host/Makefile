# Host unit tests (no ESP32 needed): make -C firmware/test/host
CC      ?= cc
CFLAGS  ?= -std=c11 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined
MAIN    := ../../main
INC     := -I$(MAIN) -Istubs

all: run

build/test_fsm: test_fsm.c $(MAIN)/fsm.c | build
	$(CC) $(CFLAGS) $(INC) $^ -o $@
build/test_evt_ring: test_evt_ring.c $(MAIN)/evt_ring.c | build
	$(CC) $(CFLAGS) $(INC) $^ -o $@
build:
	mkdir -p build

run: build/test_fsm build/test_evt_ring
	./build/test_fsm
	./build/test_evt_ring

clean:
	rm -rf build
.PHONY: all run clean
