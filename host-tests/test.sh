#!/bin/sh
# Run unit tests on any host (macOS or Linux).
# The firmware repo root pins build.target to thumbv8m; the CLI --target
# here overrides it with the detected host triple.
set -eu
cd "$(dirname "$0")"
HOST=$(rustc -vV | sed -n 's/^host: //p')
exec cargo test --target "$HOST" "$@"