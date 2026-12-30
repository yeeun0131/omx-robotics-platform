#!/usr/bin/env bash
# OMX 디지털 트윈 실행: Ubuntu 기본 Python만 있으면 됩니다.
exec python3 "$(dirname "$0")/server.py" "$@"
