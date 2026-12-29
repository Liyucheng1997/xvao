"""Batch driver of the 2-D reference (multiprocess).

    python -m xv.eval2d --variants V1,V2,V3 --routes left --seeds 0-149 --methods MAIN --out experiments/r1_final/results/sim2d.csv
    python -m xv.eval2d --variants V2 --seeds 0-99 --methods SENS --set r_uav=14 --tag r14 --out .../sens2d.csv
"""

from __future__ import annotations

import argparse
import json
from multiprocessing import Pool
from pathlib import Path

import pandas as pd

from xv import core as C
from xv import sim2d
from xv.scene import EXP, world

MAIN = ["Ego-only", "Escort", "Hover-center", "Static*", "CZ-next", "CZ-RR", "CZ-TTC", "T-greedy", "Scene-IG", "Lane-IG",
        "X-VAO", "Full-info"]
ABL = ["X-VAO -TV", "X-VAO -graph", "X-VAO-S", "X-VAO-S gauss", "X-VAO modes-unif"]
SENS = ["Ego-only", "Static*", "CZ-next", "T-greedy", "Scene-IG", "Lane-IG", "X-VAO-S", "X-VAO", "Full-info"]
INTENT = ["Ego-only", "Static*", "Static-x", "Lane-IG", "X-VAO", "X-VAO infer", "X-VAO unif", "X-VAO wrong", "Full-info"]
SHIFT = ["Ego-only", "Static-nom", "Static*", "CZ-next", "Lane-IG", "X-VAO", "Full-info"]
SETS = dict(MAIN=MAIN, ABL=ABL, SENS=SENS, INTENT=INTENT, SHIFT=SHIFT, ALL=MAIN + ABL)


def seeds_arg(s: str) -> list[int]:
    out = []
    for part in s.split(","):
        if "-" in part:
            a, b = part.split("-")
            out += list(range(int(a), int(b) + 1))
        else:
            out.append(int(part))
    return out


def methods_arg(s: str) -> list[str]:
    out = []
    for part in s.split(","):
        out += SETS.get(part.strip(), [part.strip()])
    for m in out:
        assert m in C.POLICIES, m
    return out


def static_star(variant: str, route: str, cond: str) -> list | None:
    f = EXP / "static_star.json"
    if not f.exists():
        return None
    return json.loads(f.read_text()).get(f"{variant}|{route}|{cond or 'nom'}")


def overrides_for(method: str, variant: str, route: str, base: dict, cond: str = "") -> dict | None:
    """Per-run policy overrides. Static*: vantage point tuned for this variant, maneuver and condition;
    Static-nom: the point tuned for the nominal condition; Static-x: the point tuned for the other maneuver."""
    ov = dict(base)
    if method in ("Static*", "Static-nom", "Static-x"):
        if method == "Static-x":
            other = [r for r in world(variant).routes if r != route]
            xy = static_star(variant, other[0], "nom") if other else None
        else:
            xy = static_star(variant, route, cond if method == "Static*" else "nom")
        if xy is None:
            return None
        ov["xy"] = xy
    return ov


def job(a):
    variant, route, seed, methods, base, epkw, tag = a
    w = world(variant)
    ep = sim2d.make_episode(w, seed, route, **epkw)
    rows = []
    for m in methods:
        ov = overrides_for(m, variant, route, base, tag)
        if ov is None or (m == "X-VAO -graph" and not w.side_traffic):
            continue
        r = sim2d.run_episode(w, m, ep, ov)
        r["tag"] = tag
        rows.append(r)
    return rows


def run(variants, routes, seeds, methods, base=None, epkw=None, tag="", workers=22) -> pd.DataFrame:
    jobs = [(v, r, s, methods, base or {}, epkw or {}, tag) for v in variants for r in routes for s in seeds
            if r in world(v).routes]
    rows = []
    with Pool(workers) as pool:
        for res in pool.imap_unordered(job, jobs, chunksize=1):
            rows.extend(res)
    return pd.DataFrame(rows).sort_values(["variant", "route", "seed", "method"]).reset_index(drop=True)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--variants", default="V1,V2,V3")
    ap.add_argument("--routes", default="left")
    ap.add_argument("--seeds", default="0-99")
    ap.add_argument("--methods", default="MAIN")
    ap.add_argument("--set", action="append", default=[], help="override, e.g. r_uav=14 or v_uav=10")
    ap.add_argument("--ep", action="append", default=[], help="episode option, e.g. p_traffic=0.2, arr_shift=1.0")
    ap.add_argument("--tag", default="")
    ap.add_argument("--workers", type=int, default=22)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--append", action="store_true")
    args = ap.parse_args()
    base = {k: float(v) for k, v in (x.split("=") for x in args.set)}
    epkw = {}
    for x in args.ep:
        k, v = x.split("=")
        epkw[k] = tuple(float(u) for u in v.split(":")) if ":" in v else float(v)
    d = run(args.variants.split(","), args.routes.split(","), seeds_arg(args.seeds), methods_arg(args.methods), base,
            epkw, args.tag, args.workers)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    if args.append and args.out.exists():
        d = pd.concat([pd.read_csv(args.out, keep_default_na=False), d], ignore_index=True)
    d.to_csv(args.out, index=False)
    g = d.groupby(["variant", "route", "tag", "method"], sort=False).agg(
        N=("seed", "count"), cross=("cross_time_s", "mean"), expo=("exposure_s", "mean"), coll=("collision", "sum"),
        hard=("max_decel_mov", lambda x: (x > 2.5).mean()), creep=("creep_s", "mean"), tr=("tr_ig", "mean"),
        lane=("lane_ig", "mean"), scene=("scene_ig", "mean"), uav=("uav_dist_m", "mean"), ms=("plan_ms_med", "mean"))
    print(g.round(2).to_string())
    print("wrote", args.out)


if __name__ == "__main__":
    main()
