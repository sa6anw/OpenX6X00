#!/bin/sh
# OpenX6X00 as the remote head (HW_BACKEND=remote, src/hw/remote/README.md) on this PC: its own build
# folder, build-remote/, beside host/build.sh's build-host/, whose dependencies it borrows (run
# host/build.sh build once first).
#
#   host/remote.sh build        build the GUI and remote-fake-server
#   host/remote.sh fake         run the pretend server on 127.0.0.1:50100
#   host/remote.sh run [server] run the GUI against a server (default 127.0.0.1)
#   host/remote.sh test         the protocol library's, the demodulator's and the TX side's tests
set -e
cd "$(dirname "$0")/.."
TOP=$PWD
B=$TOP/build-remote
DEPS=${HOST_DEPS:-$TOP/build-host/deps}

case "${1:-build}" in
    build)
        [ -e "$DEPS/lib/libliquid.so" ] || { echo "no $DEPS: run host/build.sh build first"; exit 1; }
        cmake -S . -B "$B" -G Ninja -DHOST_BUILD=ON -DHW_BACKEND=remote -DHOST_DEPS="$DEPS" \
              -DCMAKE_BUILD_TYPE=RelWithDebInfo > /dev/null
        cmake --build "$B" --target x6100_gui params_sqlite remote-fake-server
        [ -e "$B/data/params.db" ] || { mkdir -p "$B/data"; cp "$B/params.db" "$B/data/params.db"; }
        ;;
    fake)
        exec "$B/src/remote-fake-server" "${2:-127.0.0.1}" "${3:-50100}"
        ;;
    run)
        REMOTE_SERVER=${2:-127.0.0.1} exec "$B/src/x6100_gui"
        ;;
    test)
        make -C src/hw/remote/proto test
        mkdir -p "$B"
        cc -O2 -std=gnu11 -Wall -Wextra -Isrc/hw/remote -I"$DEPS/include" -o "$B/test_rx" \
           src/hw/remote/tools/test_rx.c src/hw/remote/proto/rproto.c \
           -L"$DEPS/lib" -Wl,-rpath,"$DEPS/lib" -lliquid -lm -lpthread
        "$B/test_rx"
        cc -O2 -std=gnu11 -Wall -Wextra -Isrc/hw/remote -I"$DEPS/include" -o "$B/test_tx" \
           src/hw/remote/tools/test_tx.c src/hw/remote/remote_tx.c \
           -L"$DEPS/lib" -Wl,-rpath,"$DEPS/lib" -lliquid -lm -lpthread
        "$B/test_tx"
        ;;
    *)
        echo "usage: host/remote.sh build|fake|run [server]|test"; exit 1
        ;;
esac
