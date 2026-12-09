"""Kiểm thử tính đúng đắn: chạy `python tests.py`."""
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

def apply_changes(g, cells):
    for c in cells: g.b[c] = not g.b[c]

def test_lpa_dstar_incremental():
    rng = random.Random(3)
    for kind in ["random-20", "rooms", "maze"]:
        for trial in range(6):
            g = make_map(kind, rng, 36); s, t = sample_pair(g, rng)
            lg, dg, ag = g.copy(), g.copy(), g.copy()
            lpa, dsl = LPAStar(lg, s, t), DStarLite(dg, s, t)
            c0, _, _ = lpa.solve()
            assert abs(c0 - astar(ag, s, t).cost) < 1e-9
            for step in range(25):
                cand = [u for u in range(g.n) if u not in (s, t)]
                cells = rng.sample(cand, rng.choice([1, 3, 8]))
                for gg in (lg, dg, ag): apply_changes(gg, cells)
                lpa.cells_changed(cells); c1, p1, _ = lpa.solve()
                dsl.cells_changed(cells)
                ref = astar(ag, s, t).cost
                assert (math.isinf(ref) and math.isinf(c1)) or abs(c1 - ref) < 1e-9, (kind, trial, step, c1, ref)
                d1 = dsl.cost_to_go()
                assert (math.isinf(ref) and math.isinf(d1)) or abs(d1 - ref) < 1e-9, (kind, trial, step, d1, ref)
                if p1: assert abs(path_cost(lg, p1) - ref) < 1e-9
    print("OK  LPA* và D* Lite cho chi phí = A* tính lại từ đầu sau 25 đợt thay đổi ngẫu nhiên")

def test_dstar_moving_robot():
    rng = random.Random(4)
    for _ in range(10):
        g = make_map("random-20", rng, 36); s, t = sample_pair(g, rng)
        dg, ag = g.copy(), g.copy()
        d = DStarLite(dg, s, t); pos = s
        for step in range(40):
            if pos == t: break
            nxt = d.next_step()
            if nxt is None: break
            pos = nxt
            cand = [u for u in range(g.n) if u not in (pos, t)]
            cells = rng.sample(cand, 3)
            for gg in (dg, ag): apply_changes(gg, cells)
            # robot không được đứng trong tường
            if dg.b[pos]:
                for gg in (dg, ag): gg.b[pos] = False; 
                cells.append(pos)
            d.move_to(pos); d.cells_changed(cells)
            ref = astar(ag, pos, t).cost
            got = d.cost_to_go()
            assert (math.isinf(ref) and math.isinf(got)) or abs(got - ref) < 1e-9, (got, ref)
    print("OK  D* Lite đúng khi robot vừa đi vừa nhận thay đổi (km hoạt động đúng)")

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


def test_dstar_in_env():
    """Kiểm tra chéo: trong mô phỏng Mức 3, D* Lite phải luôn cho cùng chi phí còn lại
    với A* chạy lại từ đầu trên bản đồ niềm tin (phát hiện lỗi 'g lỗi thời', lỗi ô đích bị chặn...)."""
    from dynpath.dynamic_env import DynamicEnv
    rng = random.Random(31); ticks = 0
    for kind in ["random-20", "rooms", "maze"]:
        for pr in (0.3, 0.8):
            for ep in range(12):
                g = make_map(kind, rng, 48); s, t = sample_pair(g, rng, min_frac=0.8)
                env = DynamicEnv(g, s, t, 20, pr, 10, 5, seed=1000 + ep)
                bel = g.copy(); pos = s; seen = env.observe(pos)
                for u in seen: bel.b[u] = True
                d = DStarLite(bel, s, t)
                for _ in range(300):
                    if pos == t: break
                    obs = env.observe(pos); ch = obs ^ seen
                    for u in ch: bel.b[u] = (u in obs) or g.b[u]
                    seen = obs; d.move_to(pos)
                    if ch: d.cells_changed(ch)
                    nxt = d.next_step(); ref = astar(bel, pos, t); ticks += 1
                    assert (nxt is None) == (not ref.found)
                    if ref.found: assert abs(d.cost_to_go() - ref.cost) < 1e-6
                    if nxt is not None: pos = nxt
                    env.step(pos)
    print(f"OK  D* Lite khớp A* trên niềm tin ở {ticks} tick mô phỏng")

def test_movingai_loader():
    """Bộ đọc .map chuẩn MovingAI: '.', 'G', 'S' đi được; '@', 'O', 'T', 'W' là vật cản."""
    import tempfile, os
    from dynpath.grid import load_movingai
    txt = "type octile\nheight 4\nwidth 5\nmap\n.....\n.@@T.\n.GSW.\n..O..\n"
    with tempfile.NamedTemporaryFile("w", suffix=".map", delete=False) as f:
        f.write(txt); p = f.name
    g = load_movingai(p); os.unlink(p)
    assert (g.h, g.w) == (4, 5)
    assert [g.b[g.idx(1, c)] for c in range(5)] == [False, True, True, True, False]
    assert [g.b[g.idx(2, c)] for c in range(5)] == [False, False, False, True, False]
    assert g.b[g.idx(3, 2)] and not g.b[g.idx(0, 0)]
    print("OK  bộ đọc bản đồ MovingAI đúng định dạng")

def test_trace_and_path():
    """Ghi vết và đường đi của D* Lite/LPA* (dùng cho trang web) nhất quán với số nút mở rộng và chi phí."""
    rng = random.Random(9)
    for _ in range(10):
        g = make_map("rooms", rng, 40); s, t = sample_pair(g, rng)
        lg, dg = g.copy(), g.copy(); lpa, dsl = LPAStar(lg, s, t), DStarLite(dg, s, t); lpa.solve()
        lpa.trace, dsl.trace = [], []
        cells = rng.sample([u for u in range(g.n) if u not in (s, t)], 5)
        for gg in (lg, dg): apply_changes(gg, cells)
        lpa.cells_changed(cells); c, p, e = lpa.solve(); e2 = dsl.cells_changed(cells)
        assert len(lpa.trace) == e and len(dsl.trace) == e2
        if p: assert abs(path_cost(lg, p) - c) < 1e-9
        dp = dsl.path()
        assert (not dp and math.isinf(c)) or abs(path_cost(dg, dp) - c) < 1e-9
    print("OK  ghi vết và đường đi của LPA*/D* Lite nhất quán")

def test_episode():
    rng = random.Random(6)
    g = make_map("random-20", rng, 40); s, t = sample_pair(g, rng)
    for k in ["astar_lazy", "astar_every", "dstar_lite"]:
        r = run_episode(g, s, t, k, seed=11)
        print("   ", k, {a: (round(b, 3) if isinstance(b, float) else b) for a, b in r.items()})
        assert r["success"]
    print("OK  run_episode chạy cho cả 3 tác tử")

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


if __name__ == "__main__":
    test_regressions()
    test_astar_vs_dijkstra(); test_manhattan_inadmissible()
    test_lpa_dstar_incremental(); test_dstar_moving_robot()
    test_st_astar(); test_dstar_in_env(); test_movingai_loader(); test_trace_and_path(); test_episode()
    print("TẤT CẢ KIỂM THỬ ĐẠT")
