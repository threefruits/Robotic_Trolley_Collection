# Planning times on Apple M2

Each sample measures one call to the [collection or joint controller](../../src/control.cpp). The joint controller computes commands for both robots in one call. Times are in milliseconds.

| Demonstration | Controller | Updates | Mean | Median | 95th percentile | Maximum |
|---|---|---:|---:|---:|---:|---:|
| [Single-robot collection](../single.gif) | Collection | 2,450 | 0.395 | 0.326 | 0.682 | 3.181 |
| [Two-robot transport](../together.gif) | Joint | 2,380 | 1.686 | 1.696 | 2.021 | 5.399 |
| [Full pipeline](../pipeline.gif) | Collection | 27,355 | 0.377 | 0.319 | 0.677 | 62.936 |
| [Full pipeline](../pipeline.gif) | Joint | 2,180 | 1.823 | 1.702 | 2.354 | 53.777 |

All 34,365 measured updates finished within the 100 ms simulation interval. These measurements cover one machine and workload. They exclude global route search, sensing, state estimation, simulation, validation and rendering.

## Measurement

A separate Release build used Apple Clang 15, C++17, `-O3` and acados v0.6.2. After one warm-up run of each demo, five measured rounds ran in the order single, together, pipeline. Each run started with a fresh controller and passed the [mission checks](../../src/sim.cpp).

The timer used `std::chrono::steady_clock` immediately before and after each call to `controller.collect` or `controller.convoy` in [the simulation loop](../../src/sim.cpp). Each sample includes setting bounds and parameters, preparing the initial guess, all acados iterations and retries, and extracting the command and prediction. Timings were recorded in memory and written after each run. A stationary grasp or release without a controller call contributes no sample.

## Check the results

[Raw measurements](timings.csv) record the scenario, repetition, controller, simulated time in seconds and elapsed wall time in nanoseconds. This command pools the five repetitions and computes the nearest-rank 95th percentile. Run it from the repository root.

```sh
python3 - <<'PY'
import csv, math, statistics
from collections import defaultdict

groups = defaultdict(list)
with open("output/benchmark/timings.csv") as source:
    for row in csv.DictReader(source):
        groups[row["scenario"], row["controller"]].append(int(row["elapsed_ns"]) / 1e6)

for key, values in groups.items():
    values.sort()
    n = len(values)
    stats = statistics.mean(values), statistics.median(values), values[math.ceil(.95*n)-1], max(values)
    print(*key, n, *(f"{x:.3f}" for x in stats))
PY
```
