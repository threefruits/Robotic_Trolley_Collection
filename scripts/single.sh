#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
./scripts/run.sh --demo single
exec ./scripts/render-gif.sh output/single output/single.gif
