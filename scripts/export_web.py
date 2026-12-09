"""
export_web.py - Xuất các lượt chạy do CHÍNH mã Python ghi lại thành trang web tự chứa (web/index.html).

Vì sao thiết kế như vậy?
  Trang web KHÔNG tự cài lại thuật toán. Nó chỉ PHÁT LẠI các lượt chạy Python đã ghi, nên bản đồ, vật cản,
  đường đi và số liệu giống hệt mã Python (không có hai bản cài đặt để lệch nhau).

Bốn phần của trang, mỗi phần được đối chiếu với CSV của báo cáo trước khi ghi file:
  Mức 1 (bản đồ tĩnh)       <-> results/level1_raw.csv  (so theo vị trí dòng: map, algo, expansions, cost)
  Mức 2 (biết quỹ đạo)      <-> results/level2_raw.csv  (ok, collisions, time_steps, expansions)
  Mức 3 (tầm nhìn hạn chế)  <-> results/level3_raw.csv  (success, ticks, moves, waits, cost, replans, expansions)
  Tăng dần (LPA*, D* Lite)  <-> results/incremental.csv (nút mở rộng trung bình trên TOÀN BỘ các đợt)
Chỉ cần một con số lệch là script dừng và không ghi file. Thời gian (ms) lấy từ CSV vì phụ thuộc máy.

Chạy:  python -m experiments         (tạo đủ 4 file CSV, bản đầy đủ, không --quick)
       python -m scripts.export_web          (ghi web/index.html)
"""
import json, math, random, sys
import pandas as pd
from dynpath.grid import make_map, sample_pair
from dynpath.agents import run_episode
from dynpath.astar import astar, dijkstra_map
from dynpath.spacetime import make_patrols, Schedule, st_astar, baseline_static_astar, baseline_reactive_astar
import experiments as EX

N_PAIR1 = 3     # Mức 1: số cặp Start-Goal xuất cho mỗi bản đồ (trong 10 cặp của bản đồ đầu tiên mỗi loại)
N_EP2 = 3       # Mức 2: số kịch bản xuất cho mỗi cấu hình (trong 30)
N_EP3 = 3       # Mức 3: số kịch bản xuất cho mỗi cấu hình (trong 20)
N_BATCH = 5     # Tăng dần: số đợt thay đổi đầu tiên xuất cho mỗi cấu hình (trong ~30)


def need(path, rows):
    df = pd.read_csv(path)
    if len(df) != rows:
        sys.exit(f"{path} phải là bản chạy ĐẦY ĐỦ ({rows} dòng, hiện {len(df)}). Chạy: python -m experiments")
    return df


def walls_str(g):
    return "".join("1" if b else "0" for b in g.b)


MAPN = {"random-10": "Ngẫu nhiên 10%", "random-20": "Ngẫu nhiên 20%", "random-30": "Ngẫu nhiên 30%",
        "rooms": "Phòng và cửa", "maze": "Mê cung"}


# ------------------------------------------------------------------ MỨC 1
def export_l1():
    df = need("results/level1_raw.csv", 2250)
    names = list(EX.L1_ALGOS)
    rng = random.Random(2024)
    kinds = ["random-10", "random-20", "random-30", "rooms", "maze"]
    maps = [(kind, make_map(kind, rng, 64)) for kind in kinds for _ in range(5)]   # đúng thứ tự experiments.level1
    out = [dict(kind=k, label=MAPN[k], walls=None, w=None, cases=[], agg=[]) for k in kinds]
    for mi, (kind, g) in enumerate(maps):
        for p in range(10):
            s, t = sample_pair(g, rng)
            opt = astar(g, s, t).cost
            runs = []
            for ai, name in enumerate(names):
                r = EX.L1_ALGOS[name](g, s, t)
                row = df.iloc[(mi * 10 + p) * 9 + ai]
                assert row["map"] == kind and row.algo == name, (mi, p, ai)
                assert int(row.expansions) == r.expansions and abs(float(row.cost) - r.cost) < 1e-6, \
                    f"LỆCH Mức 1: map{mi} pair{p} {name}: csv={row.expansions},{row.cost} python={r.expansions},{r.cost}"
                if mi % 5 == 0 and p < N_PAIR1:
                    runs.append(dict(exp=r.expanded, path=r.path, cost=round(r.cost, 4), expansions=r.expansions,
                                     ms=round(float(row.ms), 3)))
            if mi % 5 == 0 and p < N_PAIR1:
                o = out[mi // 5]
                o["walls"], o["w"] = walls_str(g), g.w
                o["cases"].append(dict(s=s, t=t, opt=round(opt, 4), runs=runs))
    for ki, kind in enumerate(kinds):
        x = df[df["map"] == kind]
        for name in names:
            y = x[x.algo == name]
            out[ki]["agg"].append(dict(n=len(y), exp=float(y.expansions.mean()), over=float((y.ratio.mean() - 1) * 100),
                                       worst=float((y.ratio.max() - 1) * 100), ms=float(y.ms.mean())))
    return dict(algos=names, maps=out)


# ------------------------------------------------------------------ MỨC 2
L2N = {"static": "A* tĩnh (bỏ qua vật cản)", "reactive": "A* replan (không dự đoán)", "st": "ST-A* (biết quỹ đạo)"}


def export_l2():
    df = need("results/level2_raw.csv", 810)
    rng = random.Random(7)
    cfgs, gi = [], 0
    for kind in ["random-10", "rooms", "maze"]:
        for n_obs in [5, 10, 20]:
            cfg = dict(label=f"{MAPN[kind]}, {n_obs} vật cản tuần tra", map=kind, n_obs=n_obs, scen=[], agg=[])
            done = guard = 0
            while done < 30 and guard < 600:
                guard += 1
                g = make_map(kind, rng, 31, diag_cost=1.0)
                s, t = sample_pair(g, rng)
                obs = make_patrols(g, rng, n_obs, length=(4, 8))
                sch = Schedule(obs, 200)
                if s in sch.occ[0] or t in sch.occ[0]:
                    continue
                hmap = dijkstra_map(g, t)
                st = st_astar(g, s, t, sch, h_map=hmap)
                if not st.found:
                    continue
                a, col_a = baseline_static_astar(g, s, t, sch)
                rr, col_r = baseline_reactive_astar(g, s, t, sch)
                res = [("static", a, col_a), ("reactive", rr, col_r), ("st", st, 0)]
                runs = {}
                for j, (key, r, col) in enumerate(res):
                    row = df.iloc[gi * 3 + j]
                    assert row.algo == L2N[key] and row["map"] == kind and int(row.n_obs) == n_obs, (gi, key)
                    assert int(row.collisions) == col and int(row.expansions) == r.expansions, f"LỆCH Mức 2 {gi} {key}"
                    ts = float(row.time_steps)
                    assert (math.isnan(ts) and not r.found) or abs(ts - r.cost) < 1e-9, f"LỆCH thời gian Mức 2 {gi} {key}"
                    P = getattr(r, "trajectory", r.path)     # quỹ đạo đầy đủ, kể cả lượt không tới đích
                    ct = [i for i, (u, v) in enumerate(zip(P, P[1:])) if sch.collides(u, v, i)]
                    assert len(ct) == col, f"LỆCH số va chạm tính lại Mức 2 {gi} {key}: {len(ct)} vs {col}"
                    runs[key] = dict(path=P, col=ct, ncol=col, found=r.found, ok=bool(row.ok), expansions=r.expansions,
                                     ms=round(float(row.ms), 3), time=None if math.isnan(ts) else ts)
                gi += 1
                done += 1
                if done <= N_EP2:
                    T = max(len(getattr(r, "trajectory", r.path)) for _, r, _ in res) + 1
                    cfg["scen"].append(dict(walls=walls_str(g), w=g.w, s=s, t=t, lb=hmap[s],
                                            obs=[[o.pos(tt) for o in obs] for tt in range(T + 1)], runs=runs))
            x = df[(df["map"] == kind) & (df.n_obs == n_obs)]
            for key in ["static", "reactive", "st"]:
                y = x[x.algo == L2N[key]]
                cfg["agg"].append(dict(n=len(y), ok=float(y.ok.mean()), col=float(y.collisions.mean()),
                                       slow=float(y.time_steps.mean() / y.lb.mean()), exp=float(y.expansions.mean()),
                                       ms=float(y.ms.mean())))
            cfgs.append(cfg)
    assert gi * 3 == len(df)
    return dict(algos=[L2N[k] for k in ["static", "reactive", "st"]], cfgs=cfgs)


# ------------------------------------------------------------------ MỨC 3
L3 = ["astar_lazy", "astar_every", "dstar_lite"]
L3N = {"astar_lazy": "A* replan khi bị chặn", "astar_every": "A* replan mỗi tick", "dstar_lite": "D* Lite"}


def export_l3():
    df = need("results/level3_raw.csv", 900)
    rng = random.Random(31)
    cfgs = []
    nver = [0]

    def batch(sweep, kind, movers, radius, pr=0.3):
        rows = df[(df.sweep == sweep) & (df["map"] == kind) & (df.movers == movers) & (df.radius == radius)
                  & ((df.popup_rate - pr).abs() < 1e-9)]
        label = {"mật độ vật cản": f"Mật độ vật cản: {MAPN[kind]}, {movers} vật cản đi ngẫu nhiên",
                 "tầm nhìn": f"Tầm nhìn R = {radius}: {MAPN[kind]}, {movers} vật cản",
                 "tốc độ xuất hiện": f"Vật cản bật lên {pr}/tick: {MAPN[kind]}, {movers} vật cản"}[sweep]
        agg = {}
        for a in L3:
            x = rows[rows.agent == a]; ok = x[x.success]
            agg[a] = dict(n=len(x), success=float(x.success.mean()), ratio=float((ok.cost / ok.base).mean()),
                          ticks=float(x.ticks.mean()), waits=float(x.waits.mean()), replans=float(x.replans.mean()),
                          expansions=float(x.expansions.mean()), ms=float(x.plan_time.mean() * 1000))
        cfg = dict(label=label, radius=radius, agg=agg, scen=[])
        cfgs.append(cfg)
        for e in range(20):
            g = make_map(kind, rng, 48)
            s, t = sample_pair(g, rng, min_frac=0.8)
            keep = e < N_EP3          # chỉ lưu N_EP3 lượt đầu để phát lại, nhưng đối chiếu CẢ 20 lượt
            sc = dict(walls=walls_str(g), w=g.w, s=s, t=t, runs={})
            for a in L3:
                r = run_episode(g, s, t, a, seed=1000 + e, n_movers=movers, popup_rate=pr, radius=radius,
                                max_ticks=500, record=keep)
                row = rows[(rows.agent == a) & (rows.episode == e)]
                assert len(row) == 1
                row = row.iloc[0]
                for k in ["ticks", "moves", "waits", "replans", "expansions"]:
                    assert int(row[k]) == r[k], f"LỆCH Mức 3 {k}: {label} ep{e} {a}: csv={row[k]} python={r[k]}"
                assert bool(row.success) == r["success"] and abs(float(row.cost) - r["cost"]) < 1e-6
                nver[0] += 1
                if not keep:
                    continue
                sc["runs"][a] = dict(success=r["success"], ticks=r["ticks"], waits=r["waits"], cost=round(r["cost"], 3),
                                     base=round(float(row.base), 3), replans=r["replans"], expansions=r["expansions"],
                                     ms=round(float(row.plan_time) * 1000, 2), traj=r["traj"],
                                     dyn=[sorted(d) for _, d, _ in r["snaps"]], st=[list(x) for x in r["stats"]])
            if keep:
                cfg["scen"].append(sc)

    for kind in ["random-20", "rooms", "maze"]:
        for movers in [5, 15, 30]:
            batch("mật độ vật cản", kind, movers, 5)
    for radius in [2, 5, 10]:
        batch("tầm nhìn", "random-20", 15, radius)
    for pr in [0.0, 0.3, 0.8]:
        batch("tốc độ xuất hiện", "random-20", 10, 5, pr)
    assert nver[0] == len(df), nver
    return dict(algos=[L3N[a] for a in L3], keys=L3, cfgs=cfgs)


# ------------------------------------------------------------------ TĂNG DẦN
INC = ["A* tính lại", "LPA*", "D* Lite"]
REG = {"gần start": "gần Start", "gần goal": "gần Goal", "ngẫu nhiên": "ngẫu nhiên"}


def export_inc():
    df = pd.read_csv("results/incremental.csv")
    if int(df.batches.max()) != 30:
        sys.exit("results/incremental.csv phải là bản chạy đầy đủ (30 đợt/cấu hình). Chạy: python -m experiments --level inc")
    cfgs, cur, sums = [], {}, {}

    def hook(ev, d):
        if ev == "config":
            base = d["base"]
            cur.clear()
            cur.update(cfg=dict(label=f"{MAPN[d['kind']]}, thay đổi {REG[d['region']]}, {d['k']} ô mỗi đợt",
                                key=(d["kind"], d["region"], d["k"]), walls=walls_str(base), w=base.w, s=d["s"], t=d["t"],
                                batches=[], agg=[]), sums=[0, 0, 0], nb=0)
            cfgs.append(cur["cfg"])
        else:
            e = d["e"]
            for i in range(3):
                cur["sums"][i] += e[i]
            cur["nb"] += 1
            cur["cfg"]["_sums"], cur["cfg"]["_nb"] = list(cur["sums"]), cur["nb"]
            if d["idx"] < N_BATCH:
                cur["cfg"]["batches"].append(dict(
                    new=d["new"], prev=d["prev"], cost=round(d["cost"], 4),
                    runs=[dict(exp=d["ref"].expanded, path=d["ref"].path, n=e[0]),
                          dict(exp=d["lpa_trace"], path=d["lpa_path"], n=e[1]),
                          dict(exp=d["dsl_trace"], path=d["dsl_path"], n=e[2])]))

    EX.incremental(False, hook=hook)
    cfgs = [c for c in cfgs if c.get("_nb")]
    for c in cfgs:
        kind, region, k = c["key"]
        for i, name in enumerate(INC):
            row = df[(df["map"] == kind) & (df.region == region) & (df.k == k) & (df.algo == name)]
            assert len(row) == 1
            row = row.iloc[0]
            mean = c["_sums"][i] / c["_nb"]
            assert int(row.batches) == c["_nb"] and abs(float(row.exp_per_update) - mean) < 1e-9, \
                f"LỆCH tăng dần {c['key']} {name}: csv={row.exp_per_update} python={mean}"
            c["agg"].append(dict(exp=mean, ms=float(row.ms_per_update), nb=c["_nb"]))
        for key in ["_sums", "_nb", "key"]:
            c.pop(key, None)
    assert len(cfgs) * 3 == len(df), (len(cfgs), len(df))
    return dict(algos=INC, cfgs=cfgs)



def main():
    data = dict(l1=export_l1(), l2=export_l2(), l3=export_l3(), inc=export_inc(),
                meta=dict(l1=2250, l2=810, l3=900, inc=len(pd.read_csv('results/incremental.csv'))))
    tpl = open("web/template.html", encoding="utf-8").read()
    html = tpl.replace("/*__DATA__*/null", json.dumps(data, separators=(",", ":"), ensure_ascii=False))
    open("web/index.html", "w", encoding="utf-8").write(html)
    print("Đã đối chiếu với CSV: Mức 1, Mức 2, Mức 3 và tăng dần đều KHỚP 100%.")
    print(f"Ghi web/index.html ({len(html)/1e6:.2f} MB)")

if __name__ == "__main__":
    main()
