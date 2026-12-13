#!/bin/sh
# Start Roz from this directory (logs go to ./logs).
cd "$(dirname "$0")" && exec python3 -m roz "$@"
