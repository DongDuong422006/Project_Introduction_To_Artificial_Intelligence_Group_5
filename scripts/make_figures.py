"""make_figures.py - Vẽ toàn bộ hình cho báo cáo từ results/*.csv:  python -m scripts.make_figures"""
import math, random
import numpy as np, pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap

from dynpath.grid import make_map, sample_pair
from dynpath.astar import astar, dijkstra, greedy_best_first
from dynpath.agents import run_episode
from dynpath.dynamic_env import DynamicEnv

plt.rcParams.update({"savefig.bbox": "tight", "savefig.pad_inches": 0.15, "font.size": 10, "axes.grid": True, "grid.alpha": .3, "figure.dpi": 130})
FIG = "figures"
COL = {"A* tính lại": "#d95f02", "LPA*": "#1b9e77", "D* Lite": "#7570b3"}


def draw_grid(ax, g, expanded=None, path=None, s=None, t=None, dyn=None, belief=None, traj=None, title=""):
    img = np.zeros((g.h, g.w))
    for u in range(g.n):
        r, c = g.rc(u)
        if g.b[u]: img[r, c] = 1
    if expanded:
        for u in expanded:
            r, c = g.rc(u); img[r, c] = 0.45
    ax.imshow(img, cmap=ListedColormap(["white", "#bfd7ea", "#222222"]), vmin=0, vmax=1, interpolation="nearest") \
        if expanded else ax.imshow(img, cmap="Greys", vmin=0, vmax=1.6, interpolation="nearest")
    if dyn:
        ys, xs = zip(*[g.rc(u) for u in dyn]); ax.scatter(xs, ys, c="#e41a1c", s=14, marker="s", zorder=3, label="vật cản động")
    if traj:
        ys, xs = zip(*[g.rc(u) for u in traj]); ax.plot(xs, ys, "-", c="#1f78b4", lw=1.8, zorder=4)
    if path:
        ys, xs = zip(*[g.rc(u) for u in path]); ax.plot(xs, ys, "-", c="#d95f02", lw=1.8, zorder=4)
    if s is not None:
        r, c = g.rc(s); ax.scatter([c], [r], c="#2ca02c", s=60, marker="o", zorder=5, edgecolors="k")
    if t is not None:
        r, c = g.rc(t); ax.scatter([c], [r], c="#ffd700", s=90, marker="*", zorder=5, edgecolors="k")
    ax.set_title(title, fontsize=10); ax.set_xticks([]); ax.set_yticks([]); ax.grid(False)


def fig_maps():
    rng = random.Random(5)
    fig, axs = plt.subplots(1, 3, figsize=(11, 3.8))
    for ax, (kind, name) in zip(axs, [("random-20", "Ngẫu nhiên 20%"), ("rooms", "Phòng & cửa"), ("maze", "Mê cung (có vòng)")]):
        g = make_map(kind, rng, 64); s, t = sample_pair(g, rng)
        r = astar(g, s, t)
        draw_grid(ax, g, path=r.path, s=s, t=t, title=f"{name}\nA*: {r.expansions} nút mở rộng, chi phí {r.cost:.1f}")
    plt.tight_layout(); plt.savefig(f"{FIG}/fig1_maps.png"); plt.close()


def fig_search_effort():
    rng = random.Random(11)
    g = make_map("random-20", rng, 64); s, t = sample_pair(g, rng, min_frac=1.0)
    fig, axs = plt.subplots(1, 3, figsize=(11, 3.9))
    for ax, (nm, r) in zip(axs, [("Dijkstra (h=0)", dijkstra(g, s, t)), ("A* (octile)", astar(g, s, t)),
                                  ("Greedy best-first", greedy_best_first(g, s, t))]):
        draw_grid(ax, g, expanded=r.expanded, path=r.path, s=s, t=t,
                  title=f"{nm}\n{r.expansions} nút, chi phí {r.cost:.1f}")
    plt.tight_layout(); plt.savefig(f"{FIG}/fig2_search_effort.png"); plt.close()


def fig_level1():
    d = pd.read_csv("results/level1_raw.csv")
    order = list(d.algo.unique())
    m = d.groupby("algo").agg(exp=("expansions", "mean"), ratio=("ratio", "mean")).loc[order]
    fig, axs = plt.subplots(1, 2, figsize=(11, 4))
    cols = ["#999", "#e7298a", "#1b9e77", "#66a61e", "#a6761d", "#e6ab02", "#7570b3", "#7570b3", "#7570b3"]
    axs[0].barh(order, m.exp, color=cols); axs[0].set_xscale("log"); axs[0].invert_yaxis()
    axs[0].set_xlabel("số nút mở rộng trung bình (log)"); axs[0].set_title("Công sức tìm kiếm")
    for i, v in enumerate(m.exp): axs[0].text(v * 1.05, i, f"{v:.0f}", va="center", fontsize=8)
    axs[1].barh(order, (m.ratio - 1) * 100, color=cols); axs[1].invert_yaxis()
    axs[1].set_xlabel("chi phí vượt tối ưu (%)"); axs[1].set_title("Chất lượng đường đi")
    axs[1].set_yticklabels([])
    for i, v in enumerate((m.ratio - 1) * 100): axs[1].text(v + .1, i, f"{v:.1f}%", va="center", fontsize=8)
    plt.tight_layout(); plt.savefig(f"{FIG}/fig3_level1.png"); plt.close()


def fig_level2():
    d = pd.read_csv("results/level2_raw.csv")
    algos = list(d.algo.unique()); ns = sorted(d.n_obs.unique())
    cols = ["#d95f02", "#e6ab02", "#1b9e77"]
    fig, axs = plt.subplots(1, 3, figsize=(12, 3.8))
    w = 0.26
    for j, (met, ttl, yl) in enumerate([("ok", "Tỉ lệ đến đích KHÔNG va chạm", "tỉ lệ"),
                                        ("collisions", "Số va chạm trung bình / lượt", "va chạm"),
                                        ("slow", "Thời gian đến đích / cận dưới", "tỉ số (1.0 = tối ưu)")]):
        for i, a in enumerate(algos):
            vals = []
            for n in ns:
                x = d[(d.algo == a) & (d.n_obs == n)]
                if met == "slow":
                    xx = x.dropna(subset=["time_steps"]); vals.append((xx.time_steps / xx.lb).mean())
                else: vals.append(x[met].mean())
            axs[j].bar(np.arange(len(ns)) + (i - 1) * w, vals, w, label=a, color=cols[i])
        axs[j].set_xticks(range(len(ns))); axs[j].set_xticklabels([f"{n} vật cản" for n in ns])
        axs[j].set_title(ttl, fontsize=10); axs[j].set_ylabel(yl)
    axs[0].legend(fontsize=7, loc="lower left")
    plt.tight_layout(); plt.savefig(f"{FIG}/fig4_level2.png"); plt.close()


def fig_incremental():
    d = pd.read_csv("results/incremental.csv")
    maps = list(d["map"].unique()); regs = ["gần start", "gần goal", "ngẫu nhiên"]
    fig, axs = plt.subplots(len(maps), 3, figsize=(12, 3.5 * len(maps)), squeeze=False)
    for i, mp in enumerate(maps):
        for j, rg in enumerate(regs):
            ax = axs[i][j]; x = d[(d["map"] == mp) & (d.region == rg)]
            ks = sorted(x.k.unique()); w = 0.27
            for q, a in enumerate(["A* tính lại", "LPA*", "D* Lite"]):
                y = [x[(x.k == k) & (x.algo == a)].exp_per_update.mean() for k in ks]
                ax.bar(np.arange(len(ks)) + (q - 1) * w, np.maximum(y, 0.5), w, label=a, color=COL[a])
            ax.set_yscale("log"); ax.set_xticks(range(len(ks))); ax.set_xticklabels([f"k={k}" for k in ks])
            ax.set_title(f"{mp} - thay đổi {rg}", fontsize=9)
            if j == 0: ax.set_ylabel("nút mở rộng / lần cập nhật (log)")
    axs[0][0].legend(fontsize=8)
    plt.tight_layout(); plt.savefig(f"{FIG}/fig5_incremental.png"); plt.close()


def fig_level3():
    d = pd.read_csv("results/level3_raw.csv")
    names = {"astar_lazy": "A* replan (khi bị chặn)", "astar_every": "A* replan (mỗi tick)", "dstar_lite": "D* Lite"}
    cols = {"astar_lazy": "#e6ab02", "astar_every": "#d95f02", "dstar_lite": "#7570b3"}
    fig, axs = plt.subplots(2, 3, figsize=(13, 7))
    sweeps = [("mật độ vật cản", "movers", "số vật cản đi ngẫu nhiên"), ("tầm nhìn", "radius", "bán kính tầm nhìn R"),
              ("tốc độ xuất hiện", "popup_rate", "xác suất vật cản mới / tick")]
    for j, (sw, col, lab) in enumerate(sweeps):
        x = d[d.sweep == sw]; vals = sorted(x[col].unique()); w = 0.27
        for q, a in enumerate(["astar_lazy", "astar_every", "dstar_lite"]):
            e = [x[(x[col] == v) & (x.agent == a)].expansions.mean() for v in vals]
            axs[0][j].bar(np.arange(len(vals)) + (q - 1) * w, e, w, color=cols[a], label=names[a])
            c = []
            for v in vals:
                y = x[(x[col] == v) & (x.agent == a) & (x.success)]
                c.append((y.cost / y.base).mean())
            axs[1][j].bar(np.arange(len(vals)) + (q - 1) * w, c, w, color=cols[a])
        for r in (0, 1):
            axs[r][j].set_xticks(range(len(vals))); axs[r][j].set_xticklabels(vals); axs[r][j].set_xlabel(lab)
        axs[0][j].set_yscale("log")
        axs[1][j].set_ylim(1.0, max(1.25, axs[1][j].get_ylim()[1]))
    axs[0][0].set_ylabel("tổng nút mở rộng / lượt (log)"); axs[1][0].set_ylabel("chi phí thực / chi phí A* tĩnh")
    axs[0][0].legend(fontsize=8)
    plt.tight_layout(); plt.savefig(f"{FIG}/fig6_level3.png"); plt.close()


def fig_trajectory_and_gif():
    rng = random.Random(8)
    g = make_map("rooms", rng, 48); s, t = sample_pair(g, rng, min_frac=1.0)
    r = run_episode(g, s, t, "dstar_lite", seed=5, n_movers=15, popup_rate=0.5, radius=5, record=True)
    snaps = r["snaps"]; n = len(snaps)
    idx = [0, n // 3, 2 * n // 3, n - 1]
    fig, axs = plt.subplots(1, 4, figsize=(14, 3.9))
    for ax, k in zip(axs, idx):
        pos, dyn, seen = snaps[k]
        draw_grid(ax, g, s=pos, t=t, dyn=dyn, traj=r["traj"][:k + 1], title=f"tick {k}")
        rr, cc = g.rc(pos); R = 5
        ax.add_patch(plt.Rectangle((cc - R - .5, rr - R - .5), 2 * R + 1, 2 * R + 1, fill=False, ec="#2ca02c", lw=1.2, ls="--"))
    plt.suptitle("D* Lite trên bản đồ phòng: ô vuông đỏ = vật cản động, khung xanh = tầm nhìn R=5, đường xanh = quỹ đạo", fontsize=10)
    plt.tight_layout(); plt.savefig(f"{FIG}/fig7_trajectory.png"); plt.close()
    # GIF
    import imageio.v2 as imageio
    frames = []
    for k in range(0, n, 2):
        pos, dyn, seen = snaps[k]
        fig, ax = plt.subplots(figsize=(4.8, 4.8))
        draw_grid(ax, g, s=pos, t=t, dyn=dyn, traj=r["traj"][:k + 1], title=f"D* Lite - tick {k}/{n}")
        rr, cc = g.rc(pos); R = 5
        ax.add_patch(plt.Rectangle((cc - R - .5, rr - R - .5), 2 * R + 1, 2 * R + 1, fill=False, ec="#2ca02c", lw=1.2, ls="--"))
        fig.canvas.draw(); frames.append(np.asarray(fig.canvas.buffer_rgba())[..., :3].copy()); plt.close(fig)
    imageio.mimsave(f"{FIG}/demo_dstar_lite.gif", frames, duration=0.12, loop=0)


if __name__ == "__main__":
    for f in [fig_maps, fig_search_effort, fig_level1, fig_level2, fig_incremental, fig_level3, fig_trajectory_and_gif]:
        f(); print("ok", f.__name__)
