#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
./scripts/run.sh --demo together
exec ./scripts/render-gif.sh output/together output/together.gif
