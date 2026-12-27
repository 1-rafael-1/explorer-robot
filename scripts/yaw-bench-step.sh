#!/bin/sh
# Build and run the permanent yaw-step characterisation bench on the board.
#
# `bench_yaw_step` boots straight into the scripted steady-state sweep, short
# Correction Step and Short Brake versus Coast routine and logs `bench-yaw:`
# lines under its own benchmark log gate. It moves both tracks (in-place
# rotation), so keep the robot on a clear floor, hands and cables clear, the
# rangefinders covered and the bench supply rated for at least 2 A. The run is
# a characterisation instrument, not a PASS/FAIL gate; the script only checks
# that the routine logged its completion line.
set -eu

BIN=target/thumbv8m.main-none-eabihf/release/explorer-robot
LOG=/tmp/yaw-bench-step.log

cargo build -p explorer-robot --release --features bench_yaw_step

# probe-rs runs until the target stops; a timeout exit of 124 is expected.
if timeout -k 5 120 probe-rs run --chip RP235x --protocol swd --speed 16000 \
    "$BIN" > "$LOG" 2>&1; then
    :
else
    status=$?
    if [ "$status" -ne 124 ]; then
        echo "probe-rs run (yaw-bench-step) failed with status $status" >&2
        exit 1
    fi
fi

grep 'bench-yaw:' "$LOG" || true

if grep -q 'bench-yaw: complete status=ok' "$LOG"; then
    exit 0
fi

echo "bench-yaw: no complete status=ok line in $LOG" >&2
exit 1
