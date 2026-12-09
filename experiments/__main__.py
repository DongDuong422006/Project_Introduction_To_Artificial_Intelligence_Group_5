import argparse, time
from . import level1, level2, level3, incremental

def main():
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

if __name__ == "__main__":
    main()
