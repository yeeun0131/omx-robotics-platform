#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"

PORT="${1:-8100}"
shift 2>/dev/null || true

PYTHON_BIN="python3"
if [ -x ".venv/bin/python3" ]; then
  PYTHON_BIN=".venv/bin/python3"
fi

exec "$PYTHON_BIN" -m backend.core.server --host 0.0.0.0 --port "$PORT" "$@"
