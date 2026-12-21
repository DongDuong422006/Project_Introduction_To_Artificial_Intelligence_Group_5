"""Experiment: level2."""
from ._common import OUT, Schedule, baseline_reactive_astar, baseline_static_astar, dijkstra_map, ensure_output_dirs, make_map, make_patrols, math, pd, random, sample_pair, st_astar

def level2(quick):
    ensure_output_dirs()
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
                                 expansions=a.expansions, ms=a.time * 1000, lb=lb,
                                 max_open=a.max_open, states_stored=a.states_stored))
                rows.append(dict(map=kind, n_obs=n_obs, algo="A* replan (không dự đoán)",
                                 ok=(rr.found and col_r == 0), collisions=col_r,
                                 time_steps=rr.cost if rr.found else math.nan,
                                 expansions=rr.expansions, ms=rr.time * 1000, lb=lb,
                                 max_open=rr.max_open, states_stored=rr.states_stored))
                rows.append(dict(map=kind, n_obs=n_obs, algo="ST-A* (biết quỹ đạo)",
                                 ok=True, collisions=0, time_steps=st.cost,
                                 expansions=st.expansions, ms=st.time * 1000, lb=lb,
                                 max_open=st.max_open, states_stored=st.states_stored))
    df = pd.DataFrame(rows)
    df.to_csv(f"{OUT}/level2_raw.csv", index=False)
    print("== MỨC 2 xong:", len(df), "dòng")
    return df
