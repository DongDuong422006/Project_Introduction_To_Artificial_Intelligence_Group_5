"""
experiments.py - Chạy toàn bộ thí nghiệm và xuất CSV + hình.

    python experiments.py            # đầy đủ (vài phút)
    python experiments.py --quick    # bản rút gọn để thử nhanh
    python experiments.py --level 1  # chỉ một mức (1, 2, 3 hoặc inc)
    python experiments.py --movingai path/to/file.map   # thêm bản đồ MovingAI thật vào Mức 1

Mọi thứ dùng hạt giống (seed) cố định -> chạy lại cho đúng cùng số liệu.
"""
import argparse, math, os, random, statistics, time
import pandas as pd

from dynpath.grid import make_map, sample_pair, load_movingai
from dynpath.astar import astar, dijkstra, greedy_best_first, dijkstra_map, path_cost
from dynpath.lpa_star import LPAStar
from dynpath.dstar_lite import DStarLite
from dynpath.spacetime import (make_patrols, Schedule, st_astar,
                               baseline_static_astar, baseline_reactive_astar)
from dynpath.agents import run_episode

OUT, FIG = "results", "figures"
os.makedirs(OUT, exist_ok=True); os.makedirs(FIG, exist_ok=True)


# ============================ MỨC 1: tĩnh =============================
L1_ALGOS = {
    "Dijkstra":            lambda g, s, t: dijkstra(g, s, t),
    "Greedy (octile)":     lambda g, s, t: greedy_best_first(g, s, t),
    "A* (octile)":         lambda g, s, t: astar(g, s, t, "octile"),
    "A* (euclid)":         lambda g, s, t: astar(g, s, t, "euclid"),
    "A* (chebyshev)":      lambda g, s, t: astar(g, s, t, "chebyshev"),
    "A* (manhattan)":      lambda g, s, t: astar(g, s, t, "manhattan"),
    "WA* w=1.5":           lambda g, s, t: astar(g, s, t, "octile", weight=1.5),
    "WA* w=2":             lambda g, s, t: astar(g, s, t, "octile", weight=2.0),
    "WA* w=5":             lambda g, s, t: astar(g, s, t, "octile", weight=5.0),
}


def level1(quick, movingai=None):
    rng = random.Random(2024)
    kinds = ["random-10", "random-20", "random-30", "rooms", "maze"]
    n_maps, n_pairs = (2, 4) if quick else (5, 10)
    rows = []
    maps = []
    for kind in kinds:
        for m in range(n_maps):
            maps.append((kind, make_map(kind, rng, 64)))
    for path in (movingai or []):
        maps.append((os.path.basename(path), load_movingai(path)))
    for kind, g in maps:
        for _ in range(n_pairs):
            s, t = sample_pair(g, rng)
            opt = astar(g, s, t).cost
            for name, fn in L1_ALGOS.items():
                r = fn(g, s, t)
                rows.append(dict(map=kind, algo=name, expansions=r.expansions,
                                 cost=r.cost, opt=opt, ratio=r.cost / opt if opt else 1.0,
                                 ms=r.time * 1000))
    df = pd.DataFrame(rows)
    df.to_csv(f"{OUT}/level1_raw.csv", index=False)
    summ = df.groupby(["map", "algo"], sort=False).agg(
        expansions=("expansions", "mean"), ratio=("ratio", "mean"),
        ratio_max=("ratio", "max"), ms=("ms", "mean")).reset_index()
    summ.to_csv(f"{OUT}/level1_summary.csv", index=False)
    print("== MỨC 1 xong:", len(df), "dòng")
    return df


# ===================== MỨC 2: vật cản có quỹ đạo biết trước =====================
def level2(quick):
    rng = random.Random(7)
    kinds = ["random-10", "rooms", "maze"]
    n_obs_list = [5, 10, 20]
    eps = 8 if quick else 30
    rows = []
    for kind in kinds:
        for n_obs in n_obs_list:
            done = 0
            guard = 0
            while done < eps and guard < eps * 20:
                guard += 1
                g = make_map(kind, rng, 31, diag_cost=1.0)
                s, t = sample_pair(g, rng)
                obs = make_patrols(g, rng, n_obs, length=(4, 8))
                sch = Schedule(obs, 200)
                if s in sch.occ[0] or t in sch.occ[0]:
                    continue
                hmap = dijkstra_map(g, t)
                lb = hmap[s]
                st = st_astar(g, s, t, sch, h_map=hmap)
                if not st.found:
                    continue                      # ca không có nghiệm: bỏ, giữ lại ca khả thi
                done += 1
                a, col_a = baseline_static_astar(g, s, t, sch)
                rr, col_r = baseline_reactive_astar(g, s, t, sch)
                rows.append(dict(map=kind, n_obs=n_obs, algo="A* tĩnh (bỏ qua vật cản)",
                                 ok=col_a == 0, collisions=col_a, time_steps=a.cost,
                                 expansions=a.expansions, ms=a.time * 1000, lb=lb))
                rows.append(dict(map=kind, n_obs=n_obs, algo="A* replan (không dự đoán)",
                                 ok=(rr.found and col_r == 0), collisions=col_r,
                                 time_steps=rr.cost if rr.found else math.nan,
                                 expansions=rr.expansions, ms=rr.time * 1000, lb=lb))
                rows.append(dict(map=kind, n_obs=n_obs, algo="ST-A* (biết quỹ đạo)",
                                 ok=True, collisions=0, time_steps=st.cost,
                                 expansions=st.expansions, ms=st.time * 1000, lb=lb))
    df = pd.DataFrame(rows)
    df.to_csv(f"{OUT}/level2_raw.csv", index=False)
    print("== MỨC 2 xong:", len(df), "dòng")
    return df


# ================= Thí nghiệm tăng dần: start cố định (A* vs LPA* vs D* Lite) =================
def incremental(quick, hook=None):
    """hook (tuỳ chọn, dùng cho export_web.py): hook('config', {...}) khi bắt đầu một cấu hình và
    hook('batch', {...}) sau mỗi đợt thay đổi. Không ảnh hưởng số liệu."""
    rng = random.Random(99)
    kinds = ["random-20", "rooms"]
    ks = [1, 5, 20, 60]
    regions = ["gần start", "gần goal", "ngẫu nhiên"]
    n_batches = 12 if quick else 30
    rows = []
    for kind in kinds:
        base = make_map(kind, rng, 64)
        s, t = sample_pair(base, rng, min_frac=0.9)
        Hf = base.heuristic("octile")
        for region in regions:
            for k in ks:
                ga, gl, gd = base.copy(), base.copy(), base.copy()
                lpa, dsl = LPAStar(gl, s, t), DStarLite(gd, s, t)
                lpa.solve()
                if hook:
                    hook('config', dict(kind=kind, region=region, k=k, base=base, s=s, t=t))
                    lpa.trace, dsl.trace = [], []
                prev = []
                tot = dict(astar=0, lpa=0, dsl=0)
                tms = dict(astar=0.0, lpa=0.0, dsl=0.0)
                nb = 0
                for _ in range(n_batches):
                    for attempt in range(20):
                        # vùng chọn ô đổi
                        if region == "gần start": centre = s
                        elif region == "gần goal": centre = t
                        else: centre = None
                        if centre is None:
                            pool = list(range(base.n))
                        else:
                            cr, cc = base.rc(centre)
                            pool = [r * base.w + c for r in range(max(0, cr - 10), min(base.h, cr + 11))
                                    for c in range(max(0, cc - 10), min(base.w, cc + 11))]
                        pool = [u for u in pool if u not in (s, t) and not base.b[u] and u not in prev]
                        new = rng.sample(pool, min(k, len(pool)))
                        for u in prev: ga.b[u] = base.b[u]
                        for u in new: ga.b[u] = True
                        ref = astar(ga, s, t)
                        if ref.found:
                            break
                        # Roll back rejected candidate before retrying.
                        for u in new: ga.b[u] = base.b[u]
                    else:
                        for u in prev: ga.b[u] = True
                        continue
                    changed = list(set(prev) | set(new))
                    for u in changed:
                        gl.b[u] = ga.b[u]; gd.b[u] = ga.b[u]
                    assert ga.b == gl.b == gd.b, "Benchmark grids diverged"
                    if hook:
                        lpa.trace.clear(); dsl.trace.clear()
                    t0 = time.perf_counter(); lpa.cells_changed(changed)
                    cost_l, p_l, e_l = lpa.solve(); tl = time.perf_counter() - t0
                    t0 = time.perf_counter(); e_d = dsl.cells_changed(changed); td = time.perf_counter() - t0
                    assert abs(cost_l - ref.cost) < 1e-6 and abs(dsl.cost_to_go() - ref.cost) < 1e-6
                    tot["astar"] += ref.expansions; tot["lpa"] += e_l; tot["dsl"] += e_d
                    tms["astar"] += ref.time; tms["lpa"] += tl; tms["dsl"] += td
                    if hook:
                        hook('batch', dict(idx=nb, prev=list(prev), new=list(new), ref=ref, cost=ref.cost,
                                           lpa_trace=list(lpa.trace), lpa_path=p_l,
                                           dsl_trace=list(dsl.trace), dsl_path=dsl.path(),
                                           e=(ref.expansions, e_l, e_d)))
                    nb += 1
                    prev = new
                if nb == 0:
                    continue
                for key, name in [("astar", "A* tính lại"), ("lpa", "LPA*"), ("dsl", "D* Lite")]:
                    rows.append(dict(map=kind, region=region, k=k, algo=name,
                                     exp_per_update=tot[key] / nb, ms_per_update=tms[key] / nb * 1000,
                                     batches=nb))
    df = pd.DataFrame(rows)
    if not hook:          # chế độ hook (xuất web) không ghi đè CSV vì thời gian bị ảnh hưởng bởi việc ghi vết
        df.to_csv(f"{OUT}/incremental.csv", index=False)
    print("== THÍ NGHIỆM TĂNG DẦN xong:", len(df), "dòng")
    return df


# ===================== MỨC 3: chỉ thấy trong tầm nhìn =====================
def level3(quick):
    rng = random.Random(31)
    agents = ["astar_lazy", "astar_every", "dstar_lite"]
    rows = []
    eps = 5 if quick else 20

    def batch(sweep, kind, movers, radius, popup_rate=0.3):
        for e in range(eps):
            g = make_map(kind, rng, 48)
            s, t = sample_pair(g, rng, min_frac=0.8)
            for a in agents:
                r = run_episode(g, s, t, a, seed=1000 + e, n_movers=movers,
                                popup_rate=popup_rate, radius=radius, max_ticks=500)
                r.update(sweep=sweep, map=kind, movers=movers, radius=radius,
                         popup_rate=popup_rate, agent=a, episode=e,
                         base=astar(g, s, t).cost)
                rows.append(r)
    for kind in ["random-20", "rooms", "maze"]:
        for movers in [5, 15, 30]:
            batch("mật độ vật cản", kind, movers, 5)
    for radius in [2, 5, 10]:
        batch("tầm nhìn", "random-20", 15, radius)
    for pr in [0.0, 0.3, 0.8]:
        batch("tốc độ xuất hiện", "random-20", 10, 5, popup_rate=pr)
    df = pd.DataFrame(rows)
    df.to_csv(f"{OUT}/level3_raw.csv", index=False)
    print("== MỨC 3 xong:", len(df), "dòng")
    return df


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--level", default="all")
    ap.add_argument("--movingai", nargs="*", default=[])
    a = ap.parse_args()
    t0 = time.time()
    if a.level in ("all", "1"): level1(a.quick, a.movingai)
    if a.level in ("all", "2"): level2(a.quick)
    if a.level in ("all", "inc"): incremental(a.quick)
    if a.level in ("all", "3"): level3(a.quick)
    print(f"Tổng thời gian: {time.time() - t0:.1f}s")
