"""Reproducible microbenchmark (stdlib only). Run python -X utf8 -m benchmarks.benchmark_core."""
import argparse
import cProfile
import json
import platform
import random
import statistics
import time
from dynpath.grid import make_map, sample_pair
from dynpath.astar import astar
from dynpath.lpa_star import LPAStar
from dynpath.dstar_lite import DStarLite

def workload(size):
    rng = random.Random(715)
    totals = dict(astar=0, lpa=0, dstar=0)
    times = dict(astar=0., lpa=0., dstar=0.)
    for kind in ("random-20", "rooms", "maze"):
        for _ in range(3):
            grid = make_map(kind, rng, size)
            s, t = sample_pair(grid, rng)
            a, l, d = grid.copy(), grid.copy(), grid.copy()
            lp, ds = LPAStar(l, s, t), DStarLite(d, s, t)
            lp.solve()
            for _ in range(12):
                cells = rng.sample([u for u in range(grid.n) if u not in (s,t)], 3)
                for g in (a,l,d):
                    for u in cells:
                        g.b[u] = not g.b[u]
                start = time.perf_counter()
                ref = astar(a,s,t)
                times["astar"] += time.perf_counter()-start
                start = time.perf_counter()
                lp.cells_changed(cells)
                cost, path, exp = lp.solve()
                times["lpa"] += time.perf_counter()-start
                start = time.perf_counter()
                dexp = ds.cells_changed(cells)
                dp = ds.path()
                times["dstar"] += time.perf_counter()-start
                assert cost == ref.cost or abs(cost-ref.cost)<1e-6
                assert ds.cost_to_go() == ref.cost or abs(ds.cost_to_go()-ref.cost)<1e-6
                assert bool(path) == bool(ref.path) == bool(dp)
                totals["astar"] += ref.expansions
                totals["lpa"] += exp
                totals["dstar"] += dexp
    return times, totals

def main():
    p = argparse.ArgumentParser()
    p.add_argument("--size", type=int, default=64)
    p.add_argument("--repeats", type=int, default=3)
    p.add_argument("--profile", action="store_true")
    p.add_argument("--output")
    a = p.parse_args()
    results = [workload(a.size) for _ in range(a.repeats)]
    report = {"python": platform.python_version(), "platform": platform.platform(),
              "size": a.size, "repeats": a.repeats,
              "median_ms": {k: statistics.median(r[0][k] for r in results)*1000 for k in results[0][0]},
              "expansions": results[0][1]}
    print(json.dumps(report, indent=2))
    if a.output:
        with open(a.output,"w",encoding="utf-8") as f:
            json.dump(report,f,indent=2)
    if a.profile:
        cProfile.runctx("workload(a.size)", globals(), locals(), sort="tottime")
if __name__ == "__main__":
    main()
