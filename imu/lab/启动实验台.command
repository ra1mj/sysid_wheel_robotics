#!/bin/bash
set -eu
cd "$(dirname "$0")"
export PATH="$HOME/.local/bin:/opt/homebrew/bin:/usr/local/bin:$PATH"
export PYTHONDONTWRITEBYTECODE=1
if command -v uv >/dev/null 2>&1; then
  exec uv run --script server.py --open
fi
exec python3 -B server.py --open
