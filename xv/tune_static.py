"""Static*: the best fixed UAV vantage point in hindsight (upper bound of every static observation rule,
and of an ideally placed overhead roadside camera with the UAV's footprint).

For each (variant, route, footprint radius) an exhaustive search over a 6 m grid of hover points in the
2-D reference, scored by mean crossing time (then exposure) on TUNING seeds 1000-1047, disjoint from the
evaluation seeds. The UAV still has to fly there from its random start. Result: experiments/r1_final/static_star.json
and the full map (static_map.csv) for the "where to look" figure.

    python -m xv.tune_static --variants V1,V2,V3 --routes left,straight --r 22
"""

from __future__ import annotations

import argparse
import json
from multiprocessing import Pool

import numpy as np
import pandas as pd

from xv import core as C
from xv import sim2d
from xv.scene import EXP, world

STEP, HALF = 6.0, 60.0
TUNE_SEEDS = range(1000, 1048)


def job(a):
    variant, route, seed, cond, base, epkw, pts = a
    w = world(variant)
    ep = sim2d.make_episode(w, seed, route, **epkw)
    out = []
    for x, y in pts:
        row = sim2d.run_episode(w, "Static*", ep, dict(base, xy=(x, y)))
        out.append((variant, route, cond, seed, x, y, row["cross_time_s"], row["exposure_s"], row["collision"]))
    return out


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--variants", default="V1,V2,V3")
    ap.add_argument("--routes", default="left")
    ap.add_argument("--cond", default="nom", help="condition label (key of static_star.json)")
    ap.add_argument("--set", action="append", default=[])
    ap.add_argument("--ep", action="append", default=[])
    ap.add_argument("--workers", type=int, default=22)
    args = ap.parse_args()
    base = {k: float(v) for k, v in (x.split("=") for x in args.set)}
    epkw = {}
    for x in args.ep:
        k, v = x.split("=")
        epkw[k] = tuple(float(u) for u in v.split(":")) if ":" in v else float(v)
    f = EXP / "static_star.json"
    maps = []
    with Pool(args.workers) as pool:
        for variant in args.variants.split(","):
            w = world(variant)
            g = np.arange(-HALF, HALF + 1e-9, STEP)
            pts = [(float(w.centre[0] + dx), float(w.centre[1] + dy)) for dx in g for dy in g]
            for route in args.routes.split(","):
                if route not in w.routes:
                    continue
                jobs = [(variant, route, s, args.cond, base, epkw, pts) for s in TUNE_SEEDS]
                rows = [x for res in pool.imap_unordered(job, jobs) for x in res]
                d = pd.DataFrame(rows, columns=["variant", "route", "cond", "seed", "x", "y", "cross", "expo", "coll"])
                m = d.groupby(["variant", "route", "cond", "x", "y"], as_index=False).agg(
                    cross=("cross", "mean"), expo=("expo", "mean"), coll=("coll", "sum"))
                maps.append(m)
                b = m.sort_values(["cross", "expo"]).iloc[0]
                best = json.loads(f.read_text()) if f.exists() else {}
                best[f"{variant}|{route}|{args.cond}"] = [float(b.x), float(b.y)]
                f.write_text(json.dumps(best, indent=1))
                print(f"{variant} {route} {args.cond}: best ({b.x:.1f}, {b.y:.1f}) cross {b.cross:.2f} s expo {b.expo:.2f} "
                      f"| worst {m.cross.max():.2f} | centre ({w.centre[0]:.1f}, {w.centre[1]:.1f})", flush=True)
    out = EXP / "results" / "static_map.csv"
    new = pd.concat(maps, ignore_index=True)
    if out.exists():
        old = pd.read_csv(out)
        key = ["variant", "route", "cond"]
        done = set(map(tuple, new[key].drop_duplicates().values))
        new = pd.concat([old[[tuple(k) not in done for k in old[key].values]], new], ignore_index=True)
    new.to_csv(out, index=False)
    print("wrote", f, out)


if __name__ == "__main__":
    main()
