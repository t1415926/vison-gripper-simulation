#!/usr/bin/env bash
set -euo pipefail
SIM_BUNDLE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "$SIM_BUNDLE/scripts/python" "$SIM_BUNDLE/scripts/run_scene.py" "$@"
