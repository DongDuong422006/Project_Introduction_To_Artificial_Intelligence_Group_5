"""
experiments.py - Chạy toàn bộ thí nghiệm và xuất CSV + hình.

    python -m experiments            # đầy đủ (vài phút)
    python -m experiments --quick    # bản rút gọn để thử nhanh
    python -m experiments --level 1  # chỉ một mức (1, 2, 3 hoặc inc)
    python -m experiments --movingai path/to/file.map   # thêm bản đồ MovingAI thật vào Mức 1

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
def ensure_output_dirs():
    os.makedirs(OUT, exist_ok=True)
    os.makedirs(FIG, exist_ok=True)


# ============================ MỨC 1: tĩnh =============================
