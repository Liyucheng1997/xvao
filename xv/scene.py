"""Scene loading for the study: scene JSON + cached ego-visibility tables -> ``xv.core.World``.

Scene files live in experiments/r1_final/scenes/<variant>.json (``xv.scene_build``):
    {variant, occluders, side_traffic, routes: {name: {ego: {...}, streams: [...]}}}
A route is one candidate ego maneuver (left turn, straight); net names are unique across routes.
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np

from xv import core as C

HERE = Path(__file__).resolve().parent
EXP = HERE.parent / "experiments" / "r1_final"
OLD = HERE.parent / "experiments" / "r1_crossroad"
EGO_RANGE = 80.0               # ego sensor range [m] (roof lidar)
V_BOUND = 10.0                 # speed bound of cars: 30 km/h limit of Town10HD + 20 %
V_TRUE = (6.0, 9.5)            # speeds of the hidden cars [m/s]
SCENE_R = 70.0                 # scene-wide IG: cells within this of the junction centre
SCENE_STEP = 2                 # ... on a 2 m grid


def load_js(variant: str) -> dict:
    f = EXP / "scenes" / f"{variant}.json"
    if f.exists():
        return json.loads(f.read_text())
    js = json.loads((OLD / "scenes" / f"{variant}.json").read_text())         # legacy single-route scene
    return dict(variant=js["variant"], occluders=js["occluders"], side_traffic=js.get("side_traffic", False),
                routes={"left": dict(ego=js["ego"], streams=js["streams"])}, legacy=True)


def vis_cache(js: dict) -> Path:
    tag = "_".join(sorted(f"{o['tag']}{o['x']:.1f}{o['y']:.1f}" for o in js["occluders"]))
    h = hashlib.sha1(tag.encode()).hexdigest()[:10]
    if js.get("legacy"):
        return OLD / "cache" / f"egovis_{js['variant']}_{h}.npz"
    geo = hashlib.sha1(json.dumps({r: [(s["name"], round(s["s_cp"], 2), len(s["feeders"])) for s in v["streams"]]
                                   for r, v in js["routes"].items()}, sort_keys=True).encode()).hexdigest()[:6]
    return EXP / "cache" / f"egovis_{js['variant']}_{h}_{geo}_r{EGO_RANGE:.0f}.npz"


def scene_cells(centre: np.ndarray) -> np.ndarray | None:
    f = OLD / "cache" / "road_raster.npz"
    if not f.exists():
        return None
    d = np.load(f)
    xy = d["xy"]
    keep = (np.linalg.norm(xy - centre[None, :], axis=1) <= SCENE_R) & \
           (np.round(xy[:, 0]).astype(int) % SCENE_STEP == 0) & (np.round(xy[:, 1]).astype(int) % SCENE_STEP == 0)
    return xy[keep]


def build_world(js: dict, vis: dict | None = None) -> tuple[C.World, dict, dict]:
    """World + per-net placement geometry + per-net cell heights. ``vis``: {"route|net": table} or None."""
    routes, geo, cellz = {}, {}, {}
    centre = None
    for rname, r in js["routes"].items():
        lanes = []
        for st in r["streams"]:
            main = np.asarray(st["cells"], dtype=float)
            feeders = [dict(name=f["name"], join=int(f["join"]), xy=np.asarray(f["cells"])[:, :2], vmax=float(f["vmax"]),
                            v_true=tuple(f["v_true"])) for f in st["feeders"]]
            car = st["kind"] == "car"
            lanes.append(C.Net(st["name"], st["kind"], float(st["vmin"]), V_BOUND if car else float(st["vmax"]),
                               float(st["s_cp"]), main[:, :2], feeders, label=st["label"],
                               v_true=V_TRUE if car else tuple(st["v_true"])))
            geo[st["name"]] = dict(kind=st["kind"], main=main, down=np.asarray(st["down"], dtype=float),
                                   feeders=[(int(f["join"]), np.asarray(f["cells"], dtype=float)) for f in st["feeders"]])
            cellz[st["name"]] = np.concatenate([main[:, 2]] + [np.asarray(f["cells"])[:, 2] for f in st["feeders"]])
        e = r["ego"]
        path = np.asarray(e["path_xyz"], dtype=float)
        s = np.asarray(e["s"], dtype=float)
        s_grid = np.arange(0.0, e["s_exit"] + 10.0 + 1e-9, 0.5)
        pxy = np.stack([np.interp(s_grid, s, path[:, 0]), np.interp(s_grid, s, path[:, 1])], axis=1)
        cap = np.interp(s_grid, s, C.curvature_cap(s, np.asarray(e["kappa"], dtype=float)))
        centre = np.array([e["junction"]["cx"], e["junction"]["cy"]])
        routes[rname] = C.Route(rname, lanes, s_grid, pxy, cap, float(e["s_exit"]), centre)
    world = C.World(js["variant"], routes, centre, s_fork=float(next(iter(js["routes"].values()))["ego"]["s_entry"]),
                    scene_xy=scene_cells(centre), side_traffic=bool(js.get("side_traffic")))
    if vis is not None:
        for rname, rt in world.routes.items():
            for n in world.nets:
                key = n if js.get("legacy") else f"{rname}|{n}"
                rt.vis[n] = vis[key]
    return world, geo, cellz


_W = {}


def world(variant: str) -> C.World:
    """World with the cached ego-visibility tables (for the 2-D reference; CARLA builds the cache)."""
    if variant not in _W:
        js = load_js(variant)
        f = vis_cache(js)
        if not f.exists():
            raise FileNotFoundError(f"{f}: build it with xv.live.LiveScene('{variant}') first")
        d = np.load(f)
        _W[variant] = build_world(js, {k: d[k] for k in d})[0]
    return _W[variant]
