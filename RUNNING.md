# Setup and tests

Run the commands below from the repository root.

## Setup

Install [Pixi](https://pixi.sh/latest/installation/). The build uses the system C and C++17 compilers when Pixi does not supply them.

```sh
pixi install --locked
pixi run setup
```

[The workspace](pixi.toml) locks Python, CasADi, the build tools, Node.js and FFmpeg in [pixi.lock](pixi.lock). The first run needs network access. [The build](scripts/bootstrap.sh) fetches acados v0.6.2 and its template renderer under `.deps.nosync/`. CMake compiles the C++ simulation and generated solvers in `build-pixi.nosync/`. [The media task](scripts/media.sh) installs Playwright locally and uses Chrome if available. Otherwise it downloads Chromium.

If the checkout is in a cloud-synced directory, run `pixi config set --local detached-environments true` before installation to keep the environment in Pixi's cache.

## Run a demonstration

| Command | Initial conditions | Output |
|---|---|---|
| `pixi run single` | One robot delivers a trolley to a fixed dock with the parked leader's footprint. | [GIF](output/single.gif) · [Metrics](output/single/metrics.json) |
| `pixi run together` | The robots start at rest with ten trolleys and nominal spacing. Pedestrians start at their initial positions. | [GIF](output/together.gif) · [Metrics](output/together/metrics.json) |
| `pixi run pipeline` | All ten pickups and transport share a continuous simulation. Pedestrian positions carry through the handoff, so crossing times differ from the standalone run. | [GIF](output/pipeline.gif) · [Metrics](output/metrics.json) |

Each demo runs the [C++ simulator](src/sim.cpp) and [renders the recorded states](scripts/gif.cjs) at 20 frames per second. The full GIF speeds up the middle eight pickups. Each replay has a corresponding `trajectory.csv` in the same directory.

For simulation alone, run `pixi run simulate --demo single`, `pixi run simulate --demo together` or `pixi run simulate`. Add `--trace` for stage logs, `--output DIR` for a separate run or `--verify` to skip writing files.

## Replay controls

Run `pixi run replay` for the full pipeline, `pixi run replay single` for collection or `pixi run replay together` for transport. The player reads `replay.json` from the demo's output directory and runs the simulator if the file is missing. Git ignores these local files.

Click or press **Space** to play or pause. Drag horizontally to seek.

| Keys | Action |
|---|---|
| B / N | Previous or next stage |
| 1–9 / 0 | Pickups 1–9 or 10 in the pipeline |
| T | Jump to joint transport |
| ← / → | Seek one second. Hold Shift to step by 0.1 s |
| − / + | Halve or double playback speed |
| M / P | Toggle the full map or the planning overlays |

## Tests

Build the solvers and check the [model equations](tests/checks.cpp), both standalone demos and the complete mission.

```sh
pixi run test
```

For timing measurements and their scope, see [Planning times on Apple M2](output/benchmark/README.md).

## Replay test and optional media

The replay check and video export generate missing replays locally. These commands check playback and regenerate the [transport plots](output/transport-traces.png), [video](output/mission.mp4) and [preview](output/transport.png).

```sh
pixi run check-replay
pixi run plots
pixi run video
```
