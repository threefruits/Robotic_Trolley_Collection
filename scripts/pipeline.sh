#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
./scripts/run.sh --demo pipeline
exec ./scripts/render-gif.sh output output/pipeline.gif
