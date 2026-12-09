import random, math
from dynpath.grid import make_map, sample_pair
from dynpath.astar import astar, dijkstra, path_cost
from dynpath.lpa_star import LPAStar
from dynpath.dstar_lite import DStarLite
from dynpath.spacetime import make_patrols, Schedule, st_astar
from dynpath.astar import dijkstra_map
from dynpath.agents import run_episode

def test_astar_vs_dijkstra():
    rng = random.Random(1)
    for kind in ["random-20", "rooms", "maze", "random-30"]:
        for _ in range(8):
            g = make_map(kind, rng, 40)
            s, t = sample_pair(g, rng)
            a, d = astar(g, s, t), dijkstra(g, s, t)
            assert abs(a.cost - d.cost) < 1e-9, (kind, a.cost, d.cost)
            assert abs(path_cost(g, a.path) - a.cost) < 1e-9
            assert a.expansions <= d.expansions
    print("OK  A* == Dijkstra (tối ưu), A* mở rộng <= Dijkstra")

def test_manhattan_inadmissible():
    rng = random.Random(2); worse = 0
    for _ in range(30):
        g = make_map("random-10", rng, 40); s, t = sample_pair(g, rng)
        m = astar(g, s, t, "manhattan"); o = astar(g, s, t)
        assert m.cost >= o.cost - 1e-9
        worse += m.cost > o.cost + 1e-9
    print(f"OK  Manhattan (không admissible trên lưới 8 hướng) cho đường dài hơn ở {worse}/30 ca")
