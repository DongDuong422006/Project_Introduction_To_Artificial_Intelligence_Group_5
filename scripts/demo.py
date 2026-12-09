"""
demo.py - Xem robot chạy trên bản đồ có vật cản động.

Ví dụ:
    python -m scripts.demo                                  # lưu demo.gif (D* Lite, bản đồ phòng)
    python -m scripts.demo --show                           # mở cửa sổ xem trực tiếp (cần màn hình)
    python -m scripts.demo --agent astar_every --map maze   # đổi thuật toán / bản đồ
    python -m scripts.demo --movers 30 --radius 3 --seed 7  # nhiều vật cản hơn, tầm nhìn hẹp hơn

Chú giải: ô đen = tường | ô đỏ = vật cản động | chấm xanh lá = robot |
          sao vàng = đích | đường xanh dương = quỹ đạo đã đi | khung xanh lá nét đứt = tầm nhìn
"""
import argparse
import random

import numpy as np
import matplotlib
import matplotlib.pyplot as plt
from matplotlib import animation

from dynpath.grid import make_map, sample_pair
from dynpath.agents import run_episode, AGENTS

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--map", default="rooms", choices=["random-10", "random-20", "random-30", "rooms", "maze"])
ap.add_argument("--agent", default="dstar_lite", choices=list(AGENTS))
ap.add_argument("--size", type=int, default=48, help="kích thước bản đồ (ô)")
ap.add_argument("--movers", type=int, default=15, help="số vật cản đi ngẫu nhiên")
ap.add_argument("--popup-rate", type=float, default=0.5, help="xác suất mỗi tick có vật cản bật lên gần robot")
ap.add_argument("--radius", type=int, default=5, help="bán kính tầm nhìn")
ap.add_argument("--seed", type=int, default=8, help="hạt giống (đổi số này để có bản đồ/kịch bản khác)")
ap.add_argument("--max-ticks", type=int, default=500)
ap.add_argument("--out", default="demo.gif", help="file ảnh động đầu ra")
ap.add_argument("--fps", type=int, default=8)
ap.add_argument("--show", action="store_true", help="mở cửa sổ xem trực tiếp thay vì lưu file")
a = ap.parse_args()

if not a.show:
    matplotlib.use("Agg")

rng = random.Random(a.seed)
g = make_map(a.map, rng, a.size)
s, t = sample_pair(g, rng, min_frac=1.0)
r = run_episode(g, s, t, a.agent, seed=a.seed, n_movers=a.movers, popup_rate=a.popup_rate,
                radius=a.radius, max_ticks=a.max_ticks, record=True)
snaps, traj = r["snaps"], r["traj"]
print(f"Tác tử: {AGENTS[a.agent].name} | thành công: {r['success']} | {r['ticks']} tick "
      f"({r['moves']} bước đi, {r['waits']} lần chờ) | chi phí {r['cost']:.1f} | "
      f"nút mở rộng {r['expansions']} | thời gian lập kế hoạch {r['plan_time']*1000:.1f} ms")

wall = np.array([[g.b[g.idx(i, j)] for j in range(g.w)] for i in range(g.h)], dtype=float)
fig, ax = plt.subplots(figsize=(6, 6))
ax.imshow(wall, cmap="Greys", vmin=0, vmax=1.6, interpolation="nearest")
ax.set_xticks([]); ax.set_yticks([])
gr, gc = g.rc(t)
ax.scatter([gc], [gr], c="#ffd700", s=140, marker="*", edgecolors="k", zorder=5)
obs = ax.scatter([], [], c="#e41a1c", s=22, marker="s", zorder=3)
rob = ax.scatter([], [], c="#2ca02c", s=70, edgecolors="k", zorder=6)
line, = ax.plot([], [], "-", c="#1f78b4", lw=1.8, zorder=4)
R = a.radius
box = plt.Rectangle((0, 0), 2 * R + 1, 2 * R + 1, fill=False, ec="#2ca02c", lw=1.2, ls="--", zorder=6)
ax.add_patch(box)
title = ax.set_title("")


def update(k):
    pos, dyn, seen = snaps[k]
    pr, pc = g.rc(pos)
    rob.set_offsets([[pc, pr]])
    if dyn:
        obs.set_offsets(np.array([[g.rc(u)[1], g.rc(u)[0]] for u in dyn]))
    else:
        obs.set_offsets(np.empty((0, 2)))
    xs, ys = zip(*[(g.rc(u)[1], g.rc(u)[0]) for u in traj[:k + 1]])
    line.set_data(xs, ys)
    box.set_xy((pc - R - 0.5, pr - R - 0.5))
    title.set_text(f"{AGENTS[a.agent].name} - tick {k}/{len(snaps)}")
    return rob, obs, line, box, title


anim = animation.FuncAnimation(fig, update, frames=len(snaps), interval=1000 // a.fps, blit=False)
if a.show:
    plt.show()
else:
    anim.save(a.out, writer=animation.PillowWriter(fps=a.fps))
    print("Đã lưu ảnh động:", a.out)
