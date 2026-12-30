#!/usr/bin/env bash
# OMX Unified Platform (Teach Pendant + Digital Twin + Pen Drawing + Vision/ACT)
set -euo pipefail
cd "$(dirname "$0")"
exec bash ./pendant/run.sh "$@"
