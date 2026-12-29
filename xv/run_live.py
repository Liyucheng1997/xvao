"""Batch driver on CARLA-Air: variant x route x method x seed, one CSV row per run (resumable).

    python -m xv.run_live --variant V2 --routes left --methods MAIN --seeds 0-59 --out experiments/r1_final/results/main.csv
"""

from __future__ import annotations

import argparse
import csv
import time
import traceback
from pathlib import Path

import numpy as np

from xv import sim2d
from xv.eval2d import methods_arg, overrides_for, seeds_arg
from xv.live import LiveScene

LOG_KEYS = ("t", "s", "v", "a_cmd", "a_meas", "x", "y", "yaw", "uav_x", "uav_y", "tgt_x", "tgt_y", "hard")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--variant", required=True)
    ap.add_argument("--routes", default="left")
    ap.add_argument("--methods", default="MAIN")
    ap.add_argument("--seeds", default="0-29")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--set", action="append", default=[], help="override, e.g. r_uav=14 or v_uav=10")
    ap.add_argument("--ep", action="append", default=[], help="episode option, e.g. p_traffic=0.2")
    ap.add_argument("--tag", default="")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--airsim-port", type=int, default=41451)
    args = ap.parse_args()
    methods = methods_arg(args.methods)
    base = {k: float(v) for k, v in (x.split("=") for x in args.set)}
    epkw = {}
    for x in args.ep:
        k, v = x.split("=")
        epkw[k] = tuple(float(u) for u in v.split(":")) if ":" in v else float(v)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    done = set()
    fields = None
    if args.out.exists():
        with args.out.open() as fh:
            rd = csv.DictReader(fh)
            fields = rd.fieldnames
            for r in rd:
                done.add((r["variant"], r["route"], r["method"], int(r["seed"]), r.get("tag", "")))
    live = LiveScene(args.variant, port=args.port, airsim_port=args.airsim_port)
    W = live.world_model
    try:
        for seed in seeds_arg(args.seeds):
            for route in args.routes.split(","):
                ep = sim2d.make_episode(W, seed, route, **epkw)
                for m in methods:
                    key = (args.variant, route, m, seed, args.tag)
                    if key in done:
                        continue
                    ov = overrides_for(m, args.variant, route, base, args.tag)
                    if ov is None or (m == "X-VAO -graph" and not W.side_traffic):
                        continue
                    t0 = time.time()
                    for attempt in range(2):
                        try:
                            row = live.run(m, seed, ep, ov)
                            break
                        except Exception:
                            traceback.print_exc()
                            if attempt == 1:
                                raise
                    log = row.pop("_log", None)
                    row.pop("_trace", None)
                    row["tag"] = args.tag
                    row["wall_s"] = round(time.time() - t0, 1)
                    if log:
                        rdir = args.out.parent / "runs" / args.out.stem
                        rdir.mkdir(parents=True, exist_ok=True)
                        safe = m.replace(" ", "_").replace("/", "_").replace("*", "star")
                        np.savez_compressed(rdir / f"{args.variant}_{route}_{args.tag or 'base'}_{safe}_{seed:03d}.npz",
                                            **{k: np.array([r[k] for r in log], dtype=np.float32) for k in LOG_KEYS})
                    if fields is None:
                        fields = list(row.keys())
                    new = not args.out.exists()
                    with args.out.open("a", newline="") as fh:
                        w = csv.DictWriter(fh, fieldnames=fields, extrasaction="ignore")
                        if new:
                            w.writeheader()
                        w.writerow(row)
                    print(f"[{args.variant}|{route}|{args.tag}] seed {seed:3d} {m:14s} cfg={ep.config:6s} "
                          f"cross={row['cross_time_s']:5.2f} expo={row['exposure_s']:4.2f} coll={row['collision']} "
                          f"gap={row['min_gap_m']:5.2f} dec={row['max_decel_mov']:4.2f} tr={row['tr_ig']:4d} "
                          f"uav={row['uav_dist_m']:6.1f} plan={row['plan_ms_med']:5.1f}ms ({row['wall_s']} s)", flush=True)
    finally:
        live.close()


if __name__ == "__main__":
    main()
