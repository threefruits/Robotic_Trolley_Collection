#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ "${PIXI_PROJECT_ROOT:-}" != "$PWD" ]]; then
    exec pixi run simulate "$@"
fi
./scripts/bootstrap.sh
exec ./build-pixi.nosync/trolley "$@"
