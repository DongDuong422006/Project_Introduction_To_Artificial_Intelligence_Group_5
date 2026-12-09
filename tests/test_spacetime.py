import random, math
from dynpath.grid import make_map, sample_pair
from dynpath.astar import astar, dijkstra, path_cost
from dynpath.lpa_star import LPAStar
from dynpath.dstar_lite import DStarLite
from dynpath.spacetime import make_patrols, Schedule, st_astar
from dynpath.astar import dijkstra_map
from dynpath.agents import run_episode

def test_st_astar():
    rng = random.Random(5)
    ok = 0
    for _ in range(10):
        g = make_map("random-10", rng, 24, diag_cost=1.0); s, t = sample_pair(g, rng)
        obs = make_patrols(g, rng, 8)
        sch = Schedule(obs, 120)
        if s in sch.occ[0] or t in sch.occ[0]: continue
        res = st_astar(g, s, t, sch)
        if res.found:
            ok += 1
            for k, (u, v) in enumerate(zip(res.path, res.path[1:])):
                assert not sch.collides(u, v, k)
            assert res.cost >= dijkstra_map(g, t)[s] - 1e-9
    print(f"OK  ST-A* trả đường không va chạm ({ok} ca có nghiệm)")
