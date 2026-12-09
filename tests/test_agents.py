import random, math
from dynpath.grid import make_map, sample_pair
from dynpath.astar import astar, dijkstra, path_cost
from dynpath.lpa_star import LPAStar
from dynpath.dstar_lite import DStarLite
from dynpath.spacetime import make_patrols, Schedule, st_astar
from dynpath.astar import dijkstra_map
from dynpath.agents import run_episode

def test_episode():
    rng = random.Random(6)
    g = make_map("random-20", rng, 40); s, t = sample_pair(g, rng)
    for k in ["astar_lazy", "astar_every", "dstar_lite"]:
        r = run_episode(g, s, t, k, seed=11)
        print("   ", k, {a: (round(b, 3) if isinstance(b, float) else b) for a, b in r.items()})
        assert r["success"]
    print("OK  run_episode chạy cho cả 3 tác tử")
