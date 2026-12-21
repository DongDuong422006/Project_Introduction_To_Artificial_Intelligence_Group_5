"""Experiment: incremental."""
from ._common import DStarLite, LPAStar, OUT, astar, ensure_output_dirs, make_map, pd, random, sample_pair, time

def incremental(quick, hook=None):
    """hook (tuỳ chọn, dùng cho export_web.py): hook('config', {...}) khi bắt đầu một cấu hình và
    hook('batch', {...}) sau mỗi đợt thay đổi. Không ảnh hưởng số liệu."""
    ensure_output_dirs()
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
                mopen = dict(astar=0, lpa=0, dsl=0)
                mstates = dict(astar=0, lpa=0, dsl=0)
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
                    if ref.max_open > mopen["astar"]: mopen["astar"] = ref.max_open
                    if ref.states_stored > mstates["astar"]: mstates["astar"] = ref.states_stored
                    mopen["lpa"] = lpa.max_open; mstates["lpa"] = lpa.max_states
                    mopen["dsl"] = dsl.max_open; mstates["dsl"] = dsl.max_states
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
                                     batches=nb, max_open=mopen[key], max_states=mstates[key]))
    df = pd.DataFrame(rows)
    if not hook:          # chế độ hook (xuất web) không ghi đè CSV vì thời gian bị ảnh hưởng bởi việc ghi vết
        df.to_csv(f"{OUT}/incremental.csv", index=False)
    print("== THÍ NGHIỆM TĂNG DẦN xong:", len(df), "dòng")
    return df
