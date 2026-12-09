import random, math
from dynpath.grid import make_map, sample_pair
from dynpath.astar import astar, dijkstra, path_cost
from dynpath.lpa_star import LPAStar
from dynpath.dstar_lite import DStarLite
from dynpath.spacetime import make_patrols, Schedule, st_astar
from dynpath.astar import dijkstra_map
from dynpath.agents import run_episode

def test_regressions():
    from dynpath.grid import Grid
    from dynpath.agents import AStarLazyAgent
    from dynpath.spacetime import PatrolObstacle
    g = Grid(3, 3)
    agent = AStarLazyAgent(g, 0, 4)
    assert agent.path == [0, 4]
    g.b[1] = True
    assert not g.is_valid_move(0, 4)
    nxt = agent.decide(0, {1})
    assert nxt == 3 and g.is_valid_move(0, nxt)
    g.b[1] = False
    assert g.is_valid_move(0, 4)
    g.b[0] = True
    assert not astar(g, 0, 0).found
    g.b[0] = False
    assert not astar(g, -1, 4).found
    assert not st_astar(g, 0, 4, Schedule([PatrolObstacle([0])], 4)).found
    assert not st_astar(g, 0, 8, Schedule([], 1)).found
    # Cached geometry must always agree with the independently checked edge.
    rng = random.Random(61)
    for diagonal in (False, True):
        grid = Grid(9, 11, diagonal=diagonal)
        for _ in range(10):
            grid.b[rng.randrange(grid.n)] = True
            for u in range(grid.n):
                assert {v for v, _ in grid.neighbors(u)} == {
                    v for v in grid.around(u) if grid.is_valid_move(u, v)}
    print("OK  regression: corner cutting, endpoints, horizon, geometry")
