#!/usr/bin/env bash
# Use the Pixi Node.js and FFmpeg with a local Playwright installation.
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ "${PIXI_PROJECT_ROOT:-}" != "$PWD" ]]; then
    exec pixi run media "$@"
fi

# A fresh checkout has no generated replays. Preserve the published CSVs and metrics.
ensure_replay() (
    local demo=$1 dir=$2 scratch
    [[ -s "$dir/replay.json" ]] && return 0
    scratch=$(mktemp -d)
    trap 'rm -r "$scratch"' EXIT
    ./scripts/run.sh --demo "$demo" --output "$scratch"
    mkdir -p "$dir"
    mv "$scratch/replay.json" "$dir/replay.json"
)
if [[ ${1:-} == replay ]]; then
    demo=${2:-pipeline}
    case "$demo" in
        single|together) dir="output/$demo" ;;
        pipeline) dir=output ;;
        *) echo "Expected single, together or pipeline" >&2; exit 1 ;;
    esac
    ensure_replay "$demo" "$dir"
    set -- replay "$dir"
elif [[ ${1:-} == check-replay ]]; then
    ensure_replay single output/single
    ensure_replay together output/together
    ensure_replay pipeline output
elif [[ ${1:-} == movie && $# == 1 ]]; then
    ensure_replay pipeline output
fi

media="$PWD/.deps.nosync/media"
export NODE_PATH="$media/node_modules"
version=1.62.1
if [[ ! -x "$NODE_PATH/.bin/playwright" ]] || [[ $(node -p 'require("playwright/package.json").version') != "$version" ]]; then
    # Rendering does not need the optional native file watcher.
    npm install --prefix "$media" --omit=optional --ignore-scripts --no-audit --no-fund --save-exact "playwright@$version"
fi
if [[ -z "${BROWSER_CHANNEL:-}" ]]; then
    if [[ -d "/Applications/Google Chrome.app" ]] || command -v google-chrome >/dev/null; then
        export BROWSER_CHANNEL=chrome
    else
        export PLAYWRIGHT_BROWSERS_PATH="$media/browsers"
        export BROWSER_CHANNEL=chromium
        if ! node -e 'require("node:fs").accessSync(require("playwright").chromium.executablePath())' 2>/dev/null; then
            "$NODE_PATH/.bin/playwright" install chromium --no-shell
        fi
    fi
fi
case "${1:-}" in
    "") exit 0 ;;
    gif|movie|replay|check-replay) file=$1; shift; exec node "scripts/$file.cjs" "$@" ;;
    *) echo "Expected gif, movie, replay or check-replay" >&2; exit 1 ;;
esac
