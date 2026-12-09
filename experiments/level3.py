"""Experiment: level3."""
from ._common import OUT, astar, ensure_output_dirs, make_map, pd, random, run_episode, sample_pair

def level3(quick):
    ensure_output_dirs()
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
