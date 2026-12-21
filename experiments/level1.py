"""Experiment: level1."""
from ._common import OUT, astar, dijkstra, ensure_output_dirs, greedy_best_first, load_movingai, make_map, os, pd, random, sample_pair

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
    ensure_output_dirs()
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
                                 ms=r.time * 1000, max_open=r.max_open,
                                 states_stored=r.states_stored))
    df = pd.DataFrame(rows)
    df.to_csv(f"{OUT}/level1_raw.csv", index=False)
    summ = df.groupby(["map", "algo"], sort=False).agg(
        expansions=("expansions", "mean"), ratio=("ratio", "mean"),
        ratio_max=("ratio", "max"), ms=("ms", "mean"),
        max_open=("max_open", "mean"), states_stored=("states_stored", "mean")).reset_index()
    summ.to_csv(f"{OUT}/level1_summary.csv", index=False)
    print("== MỨC 1 xong:", len(df), "dòng")
    return df
