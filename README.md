# Robotic trolley collection and transport

This repository contains refactored C++ implementations of the planners from our work on trolley collection and collaborative transport. Both planners use modern [acados](https://github.com/acados/acados/tree/v0.6.2) to solve nonlinear optimal control problems.

| Paper | Demonstration |
|---|---|
| [Robotic Autonomous Trolley Collection with Progressive Perception and Nonlinear Model Predictive Control](https://arxiv.org/abs/2110.06648) | [Single-robot collection](#1-single-robot-collection) |
| [Collaborative Trolley Transportation System with Autonomous Nonholonomic Robots](https://arxiv.org/abs/2303.06624) | [Two-robot transport](#2-two-robot-transport) |

The [full pipeline](#3-full-pipeline) combines both planners in a terminal with fixed obstacles and seven pedestrians.

## Setup

Install [Pixi](https://pixi.sh/latest/installation/), then run these commands from the repository root.

```sh
pixi install --locked
pixi run setup
```

Setup builds acados and both solvers. Each demo saves a GIF and logs under `output/`. Run `pixi run replay` to watch the full mission locally.

## 1. Single-robot collection

**Approach → dock → return.** The [follower](src/control.cpp) estimates the trolley pose from [simulated keypoints and a close-range scan](src/sensing.cpp). It grasps the handle at 20.9 s, pushes the trolley to a fixed dock and releases it at 44.9 s.

| Simulation | Real world |
|:---:|:---:|
| ![The follower delivers a trolley to the dock](output/single.gif) | ![The robot grasps a luggage trolley](assets/real-world/trolley_collect.gif) |

```sh
pixi run single
```

## 2. Two-robot transport

**Navigate → yield → resume.** [Hybrid A*](src/planning.cpp) plans a route for ten nested trolleys. The [joint controller](src/control.cpp) maintains a [mean absolute spacing error of 1.39 mm](output/together/metrics.json). The robots stop three times for pedestrians, with the longest pause from 30.4 to 33.4 s.

| Simulation · 10 trolleys | Real world · 8 trolleys |
|:---:|:---:|
| ![Two robots steer ten trolleys through a narrow passage](output/together.gif) | ![Two robots transport eight trolleys among pedestrians](assets/real-world/trolley_trans.gif) |

```sh
pixi run together
```

## 3. Full pipeline

**Collect → stack → transport.** The follower (square) pushes one trolley at a time behind the parked leader (circle). After the tenth insertion, the follower keeps its grip. The [robots depart together](src/sim.cpp) at 561.1 s ([1:04 in the video](output/mission.mp4#t=64)) and reach the drop-off at 604.7 s.

![The follower collects ten trolleys in sequence, then both robots move the stack to the drop-off.](output/pipeline.gif)

```sh
pixi run pipeline
```

## Planning time

Mean time per controller update on an Apple M2, measured over five runs of each demo.

| Demo | Collection | Joint transport |
|---|---:|---:|
| Single-robot collection | 0.40 ms | — |
| Two-robot transport | — | 1.69 ms |
| Full pipeline | 0.38 ms | 1.82 ms |

Each joint update computes both robots’ commands. All [34,365 measured updates](output/benchmark/timings.csv) finished within the 100 ms control interval.
