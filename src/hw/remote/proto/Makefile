# The protocol library's unit tests on this PC: make -C src/hw/remote/proto test
CFLAGS ?= -O2 -g
CFLAGS += -std=c11 -Wall -Wextra -Werror

test: test_rproto
	./test_rproto

test_rproto: test_rproto.c rproto.c rproto.h
	$(CC) $(CFLAGS) -o $@ test_rproto.c rproto.c -lm

clean:
	rm -f test_rproto

.PHONY: test clean
