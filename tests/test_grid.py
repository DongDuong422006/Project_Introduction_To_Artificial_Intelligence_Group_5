import random, math
from dynpath.grid import make_map, sample_pair
from dynpath.astar import astar, dijkstra, path_cost
from dynpath.lpa_star import LPAStar
from dynpath.dstar_lite import DStarLite
from dynpath.spacetime import make_patrols, Schedule, st_astar
from dynpath.astar import dijkstra_map
from dynpath.agents import run_episode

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
