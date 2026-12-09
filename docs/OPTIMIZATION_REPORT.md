# Correctness and performance pass

Base: 05913bb. Python 3.13.15, Windows 11, same machine, three repeats, median cumulative planning time across 108 batches on 64×64 maps (random-20, rooms, maze). Initial planning and map construction excluded; path extraction included for all three. This is a targeted microbenchmark, not a universal speed claim.

| Algorithm | Before (ms) | After (ms) | Expansions before/after |
|---|---:|---:|---:|
| A* | 323.08 | 226.31 | 51759 |
| LPA* | 139.09 | 85.90 | 2492 |
| D* Lite | 118.03 | 74.85 | 1864 |

Baseline cProfile: 172016 calls to Grid.neighbors, 0.920 s self time out of 3.237 s profiled workload. Immutable geometric adjacency shared between same-sized grids removes repeated coordinate and boundary calculations; dynamic occupancy is still checked on each call. Cache bounded to two dimensions; dense geometry consumes O(N) additional memory, not yet benchmarked on large maps.

Correctness fixes: validate cached A* Lazy edges (including diagonal shoulders); roll back failed incremental benchmark candidates and assert all grids agree; reject invalid A*/ST-A* endpoints and occupied ST-A* initial state; prune states unable to meet the horizon. Existing regression suite and new targeted tests passed with python -X utf8 -m tests. Full experiments generated 2250 level1, 810 level2, 900 level3, 72 incremental rows. Web replay reported 100% agreement with regenerated CSVs; figures regenerated.

Reproduce: python -X utf8 -m benchmarks.benchmark_core --profile. Full reporting: install requirements.txt, then run the experiments, scripts.export_web and scripts.make_figures modules with -X utf8.

Remaining limitations: level2 still conditions on feasible ST-A* cases and excludes preprocessing time from its reported search time; level3 obstacle motion responds to robot position; larger maps, confidence intervals, memory and independent ST-A* optimality oracle remain future work. No claims of universal speedup or new asymptotic complexity. Dependency versions are not locked. Original benchmark artifacts remain available in the base commit.
