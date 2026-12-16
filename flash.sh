#!/bin/sh
set -u

if command -v probe-rp-usb >/dev/null 2>&1; then
    probe-rp-usb reset || echo "hot reset failed — hold BOOTSEL and re-run"
else
    echo "probe-rp-usb not found — hold BOOTSEL and re-run"
fi

i=0
while [ "$i" -lt 50 ]; do
    if picotool info >/dev/null 2>&1; then
        break
    fi
    i=$((i + 1))
    sleep 0.2
done

exec picotool load -u -v -x -t elf "$1"
