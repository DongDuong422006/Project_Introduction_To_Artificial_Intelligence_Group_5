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
    # ST-A* on default Grid (diag_cost=sqrt(2)) must still use unit-tick admissible heuristic
    st_ok = st_astar(g, 0, 8, Schedule([], 2))
    assert st_ok.found and st_ok.cost == 2.0 and st_ok.path == [0, 4, 8]
    assert st_ok.max_open >= 1 and st_ok.states_stored >= 3

    # record_expanded=False must match results and track memory metrics
    gm = make_map("random-20", random.Random(17), 24)
    sm, tm = sample_pair(gm, random.Random(18))
    r_rec = astar(gm, sm, tm, record_expanded=True)
    r_norec = astar(gm, sm, tm, record_expanded=False)
    assert r_rec.cost == r_norec.cost and r_rec.path == r_norec.path
    assert r_rec.expansions == r_norec.expansions
    assert r_rec.max_open == r_norec.max_open >= 1
    assert r_rec.states_stored == r_norec.states_stored >= r_rec.expansions
    assert len(r_rec.expanded) == r_rec.expansions and r_norec.expanded == []

    # AStarEveryAgent must not double-plan at tick 0; all agents report memory metrics
    empty = Grid(5, 5)
    ev = run_episode(empty, 0, 4, "astar_every", seed=0, n_movers=0, popup_rate=0.0)
    assert ev["success"] and ev["ticks"] == 4 and ev["replans"] == 4
    for agent_key in ("astar_lazy", "astar_every", "dstar_lite"):
        ep = run_episode(empty, 0, 4, agent_key, seed=0, n_movers=0, popup_rate=0.0)
        assert ep["max_open"] >= 1 and ep["max_states"] >= 1

    # LPA* and D* Lite handle full disconnection (empty heap) and reopening
    gl, gd = Grid(5, 5), Grid(5, 5)
    lpa, dsl = LPAStar(gl, 0, 24), DStarLite(gd, 0, 24)
    c_init, _, _ = lpa.solve()
    assert abs(c_init - dsl.cost_to_go()) < 1e-9
    seal = [18, 19, 23]  # all neighbors of goal cell 24 on 5x5
    for gg in (gl, gd):
        for u in seal:
            gg.b[u] = True
    lpa.cells_changed(seal)
    c_blocked, p_blocked, _ = lpa.solve()
    dsl.cells_changed(seal)
    assert math.isinf(c_blocked) and not p_blocked
    assert math.isinf(dsl.cost_to_go()) and dsl.next_step() is None
    for gg in (gl, gd):
        for u in seal:
            gg.b[u] = False
    lpa.cells_changed(seal)
    c_reopen, p_reopen, _ = lpa.solve()
    dsl.cells_changed(seal)
    assert abs(c_reopen - c_init) < 1e-9 and p_reopen
    assert abs(dsl.cost_to_go() - c_init) < 1e-9 and dsl.next_step() is not None
    for obj in (lpa, dsl):
        ms = obj.memory_stats()
        assert ms["max_open"] >= 1 and ms["max_states"] >= 1
        assert ms["open_now"] >= 0 and ms["states_now"] >= 1

    print("OK  regression: corner cutting, endpoints, horizon, geometry, st_astar, memory, astar_every, disconnect")
