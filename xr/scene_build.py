"""Build the crossroad scene (Town10HD junction 189) from the exported OpenDRIVE.

Offline: uses ``carla.Map(name, xodr)`` client-side, no simulator needed.
Output: ``experiments/r1_crossroad/scenes/<variant>.json`` with

* ``ego``: run-up start, path polyline (1 m spacing, arc length s), s of the
  measurement origin (s = 0 at 43 m before the junction entry, as in S5/S6),
  exit s, curvature speed cap
* ``streams``: for E, O, P the conflict point on the ego path (s_cp), the main
  chain of cells going upstream from the conflict point (1 m spacing, D_MAX m),
  the stream's direction of travel, speed bounds, and in V3 a feeder chain
* ``occluders``: parked truck / bus / van blueprints and poses

Run (carlaAir env):  python -m xr.scene_build
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import carla
import numpy as np

HERE = Path(__file__).resolve().parent
CACHE = HERE.parent / "experiments" / "r1_crossroad" / "map_cache"
OUT = HERE.parent / "experiments" / "r1_crossroad" / "scenes"

D_MAX = 120                       # main-chain length upstream of the conflict point [m] (S6: 120)
CP_HALF = 2.5                     # half length of a conflict zone along the stream [m] (S6)
S0_BEFORE_ENTRY = 43.0            # measurement origin: 43 m before the junction entry (S5: y=-50 -> stop line -7)
EXIT_AFTER_JUNCTION = 25.0        # crossing is complete 25 m into the exit leg (S5: x=-32, 25 m past the box)
RUNUP_M = 60.0                    # run-up before s = 0 to reach 8 m/s on physics

JUNCTION_ID = 189


def load_map() -> carla.Map:
    return carla.Map("Town10HD", (CACHE / "Town10HD.xodr").read_text())


def loc(x, y, z=0.0):
    return carla.Location(float(x), float(y), float(z))


def resample(pts: np.ndarray, step: float = 1.0) -> np.ndarray:
    """Resample a polyline (N, k) with k >= 2 at constant arc-length step (columns beyond xy interpolated)."""
    seg = np.linalg.norm(np.diff(pts[:, :2], axis=0), axis=1)
    keep = np.r_[True, seg > 1e-6]
    pts = pts[keep]
    seg = np.linalg.norm(np.diff(pts[:, :2], axis=0), axis=1)
    cum = np.r_[0.0, np.cumsum(seg)]
    s_new = np.arange(0.0, cum[-1] + 1e-9, step)
    return np.stack([np.interp(s_new, cum, pts[:, j]) for j in range(pts.shape[1])], axis=1)


def walk(wp: carla.Waypoint, length: float, forward: bool, step: float = 0.5, prefer=None) -> list[carla.Waypoint]:
    """Follow the lane; at a split take the branch minimising `prefer` (default: straightest)."""
    out = [wp]
    cur = wp
    d = 0.0
    while d < length:
        nxt = cur.next(step) if forward else cur.previous(step)
        if not nxt:
            break
        if len(nxt) > 1:
            key = prefer or (lambda b, c=cur: abs(ang(yaw_of(b) - yaw_of(c))))
            nxt = sorted(nxt, key=key)
        cur = nxt[0]
        out.append(cur)
        d += step
    return out


def wp_xyz(wps: list[carla.Waypoint]) -> np.ndarray:
    return np.array([[w.transform.location.x, w.transform.location.y, w.transform.location.z] for w in wps])


def yaw_of(w: carla.Waypoint) -> float:
    return w.transform.rotation.yaw


def ang(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def seg_intersect(p: np.ndarray, q: np.ndarray):
    """First intersection of polylines p, q (N,2): returns (index_p + frac, index_q + frac, point) or None."""
    for i in range(len(p) - 1):
        a, b = p[i], p[i + 1]
        r = b - a
        for j in range(len(q) - 1):
            c, d = q[j], q[j + 1]
            s = d - c
            den = r[0] * s[1] - r[1] * s[0]
            if abs(den) < 1e-12:
                continue
            t = ((c[0] - a[0]) * s[1] - (c[1] - a[1]) * s[0]) / den
            u = ((c[0] - a[0]) * r[1] - (c[1] - a[1]) * r[0]) / den
            if 0.0 <= t <= 1.0 and 0.0 <= u <= 1.0:
                return i + t, j + u, a + t * r
    return None


def build_ego(m: carla.Map) -> dict:
    """Westbound inner lane from the east, unprotected left turn into the south leg."""
    j = next(w.get_junction() for w in m.generate_waypoints(2.0) if w.is_junction and w.get_junction().id == JUNCTION_ID)
    w_app = m.get_waypoint(loc(-20.0, 16.6))
    assert abs(ang(yaw_of(w_app) - 180.0)) < 5, yaw_of(w_app)
    # junction entry on the approach lane
    cur = w_app
    while not cur.is_junction:
        cur = cur.next(0.5)[0]
    entry = cur.previous(0.5)[0]
    branches = entry.next(1.0)
    # left turn for a westbound (yaw 180) car ends heading south = +y (yaw +90)
    def turn_of(b):
        end = walk(b, 60.0, True)[-1]
        return ang(yaw_of(end) - yaw_of(entry))
    left = [b for b in branches if turn_of(b) < -60]
    assert left, [turn_of(b) for b in branches]
    # inner exit lane = the one closest to the centre line (largest |x| of road centre?) -> pick by end x
    left.sort(key=lambda b: walk(b, 60.0, True)[-1].transform.location.x, reverse=True)
    turn = walk(left[0], 70.0, True)            # through the junction and into the exit leg
    up = walk(entry, S0_BEFORE_ENTRY + RUNUP_M + 5.0, False)[::-1]
    path = np.vstack([wp_xyz(up), wp_xyz(turn)[1:]])
    path = resample(path, 1.0)
    # arc length relative to the measurement origin
    seg = np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1)
    s_abs = np.r_[0.0, np.cumsum(seg)]
    e_xy = np.array([entry.transform.location.x, entry.transform.location.y])
    s_entry = s_abs[np.argmin(np.linalg.norm(path[:, :2] - e_xy, axis=1))]
    s = s_abs - (s_entry - S0_BEFORE_ENTRY)
    # junction exit = first non-junction waypoint after the turn
    exit_wp = next(w for w in turn[1:] if not w.is_junction)
    x_xy = np.array([exit_wp.transform.location.x, exit_wp.transform.location.y])
    s_jexit = s[np.argmin(np.linalg.norm(path[:, :2] - x_xy, axis=1))]
    # curvature-based speed cap (lateral 3.5 m/s^2 like S5's V_TURN = 5.5 m/s on R = 8.75 m)
    head = np.unwrap(np.arctan2(np.gradient(path[:, 1]), np.gradient(path[:, 0])))
    kappa = np.abs(np.gradient(head) / np.maximum(np.gradient(s), 1e-6))
    kappa = np.convolve(kappa, np.ones(5) / 5.0, mode="same")
    jb = j.bounding_box
    return dict(
        path_xyz=path.round(4).tolist(),
        s=s.round(4).tolist(),
        heading=head.round(5).tolist(),
        kappa=kappa.round(5).tolist(),
        s_entry=float(S0_BEFORE_ENTRY),
        s_junction_exit=float(s_jexit),
        s_exit=float(s_jexit + EXIT_AFTER_JUNCTION),
        s_start=float(s[0]),
        lane_entry_xy=e_xy.round(3).tolist(),
        junction=dict(id=JUNCTION_ID, cx=jb.location.x, cy=jb.location.y, ex=jb.extent.x, ey=jb.extent.y),
    )


def chain_upstream(m: carla.Map, lane_loc, through_len: float, length: float) -> np.ndarray:
    """Polyline of a stream lane: from `through_len` m downstream (through the junction, straight) back upstream."""
    w = m.get_waypoint(loc(*lane_loc))
    fwd = walk(w, through_len, True, prefer=lambda b: abs(ang(yaw_of(b) - yaw_of(w))))   # straight on
    back = walk(w, length, False)
    pts = np.vstack([wp_xyz(fwd)[::-1], wp_xyz(back)[1:]])
    return pts                              # ordered downstream -> upstream


def stream_from_poly(name: str, kind: str, poly_down_up: np.ndarray, ego: dict, vmin, vmax, v_true, label: str) -> dict:
    """Conflict point = intersection with the ego path; chain = D_MAX m upstream from it at 1 m."""
    path = np.asarray(ego["path_xyz"])[:, :2]
    hit = seg_intersect(path, poly_down_up[:, :2])
    assert hit is not None, f"{name}: no intersection with the ego path"
    ip, iq, pt = hit
    s_arr = np.asarray(ego["s"])
    i0 = int(math.floor(ip))
    s_cp = float(s_arr[i0] + (ip - i0) * (s_arr[i0 + 1] - s_arr[i0]))
    k = int(math.floor(iq))
    z_cp = float(poly_down_up[k, 2])
    up = np.vstack([[pt[0], pt[1], z_cp], poly_down_up[k + 1:]])
    chain = resample(up, 1.0)[: D_MAX + 1]
    down = resample(np.vstack([[pt[0], pt[1], z_cp], poly_down_up[k::-1]]), 1.0)[:60]   # CP -> downstream
    assert len(chain) == D_MAX + 1, f"{name}: chain only {len(chain)} m"
    # direction of travel at each cell (towards the conflict point = downstream)
    d = -np.gradient(chain[:, :2], axis=0)
    yaw = np.degrees(np.arctan2(d[:, 1], d[:, 0]))
    return dict(name=name, kind=kind, label=label, vmin=vmin, vmax=vmax, v_true=list(v_true),
                s_cp=s_cp, cp_xy=[float(pt[0]), float(pt[1])], cells=chain.round(4).tolist(), down=down.round(4).tolist(),
                yaw=yaw.round(3).tolist(), feeders=[])


def feeder(name: str, stream: dict, poly_join_up: np.ndarray, vmax: float, v_true, length: int = 60) -> dict:
    """Side entry: chain of `length` cells (1 m) upstream from the join point on the stream's main chain.

    ``poly_join_up`` starts at (or next to) the join point and runs upstream along the side road."""
    cells = np.asarray(stream["cells"])
    j = int(np.argmin(np.linalg.norm(cells[:, :2] - poly_join_up[0, :2][None, :], axis=1)))
    poly = np.vstack([cells[j], poly_join_up])
    ch = resample(poly, 1.0)[1:length + 1]
    assert len(ch) == length, f"{name}: feeder only {len(ch)} m"
    d = -np.gradient(np.vstack([cells[j], ch])[:, :2], axis=0)[1:]
    yaw = np.degrees(np.arctan2(d[:, 1], d[:, 0]))
    return dict(name=name, join=j, cells=ch.round(4).tolist(), vmax=vmax, v_true=list(v_true), yaw=yaw.round(3).tolist())


def o_side_branch(m: carla.Map, lane_xy) -> np.ndarray:
    """O's real side entry: the non-straight predecessor branch at junction 719, walked upstream."""
    cur = m.get_waypoint(loc(*lane_xy))
    for _ in range(400):
        pv = cur.previous(0.5)
        if len(pv) > 1:
            side = max(pv, key=lambda b: abs(ang(yaw_of(b) - yaw_of(cur))))
            pts = wp_xyz([cur] + walk(side, 80.0, False))
            return pts
        cur = pv[0]
    raise RuntimeError("no branch found upstream of O")


def pose_on_lane(m: carla.Map, xy, back_from_stopline: float | None = None, yaw=None, lateral=0.0) -> dict:
    w = m.get_waypoint(loc(*xy))
    if back_from_stopline is not None:
        cur = w
        while not cur.is_junction:
            cur = cur.next(0.5)[0]
        w = walk(cur.previous(0.5)[0], back_from_stopline, False)[-1]
    t = w.transform
    yy = math.radians(yaw_of(w))
    rx, ry = -math.sin(yy), math.cos(yy)          # right-hand normal in CARLA's left-handed frame
    return dict(x=t.location.x + lateral * rx, y=t.location.y + lateral * ry, z=t.location.z,
                yaw=yaw_of(w) if yaw is None else yaw)


def build(variant: str, m: carla.Map | None = None) -> dict:
    m = m or load_map()
    bus = variant in ("V2", "V3")
    alleys = variant == "V3"
    ego = build_ego(m)
    # E: south leg, northbound (yaw -90) inner lane, straight through the junction
    e_poly = chain_upstream(m, (-45.3, 60.0), through_len=110.0, length=170.0)
    # O: west approach, eastbound (yaw 0) outer lane, straight through the junction
    o_poly = chain_upstream(m, (-70.0, 28.0), through_len=110.0, length=170.0)
    E = stream_from_poly("E", "car", e_poly, ego, 6.0, 12.0, (7.0, 11.0), "cross traffic from the left")
    O = stream_from_poly("O", "car", o_poly, ego, 6.0, 12.0, (7.0, 11.0), "oncoming through traffic")
    # P: exit crosswalk (y ~ 36.8) from the kerb of the ego's exit lanes (x ~ -55.5) then the sidewalk southwards
    cw_y = 36.8
    x_kerb = -55.6
    p_poly = np.array([[-35.0, cw_y, 0.2], [x_kerb, cw_y, 0.2], [x_kerb, cw_y + 160.0, 0.2]])[::-1]  # up -> down
    p_poly = resample(p_poly, 0.5)[::-1]          # downstream (crosswalk, east end) -> upstream (south)
    P = stream_from_poly("P", "ped", p_poly, ego, 0.5, 2.0, (1.0, 1.6), "pedestrians at the exit crosswalk")
    # O's lane is fed by two real roads at junction 719 (a T-junction): the main chain follows one,
    # the other is a side entry that exists in every variant; hidden traffic uses it only in V3.
    O["feeders"].append(feeder("O-side", O, o_side_branch(m, (-75.0, 28.0)), vmax=8.0, v_true=(4.0, 7.0)))
    if alleys:
        # E: service alley in the building gap at y ~ 70 (buildings end at y = 61/66), entering from the east
        e_alley = np.array([[-45.3, 70.0, E["cells"][0][2]], [20.0, 70.0, E["cells"][0][2]]])
        E["feeders"].append(feeder("E-alley", E, e_alley, vmax=8.0, v_true=(4.0, 7.0)))
    occ = [dict(tag="truck", blueprint="vehicle.carlamotors.carlacola",
                **pose_on_lane(m, (-75.0, 24.5), back_from_stopline=3.0))]
    # two vans parked end to end at the kerb of the exit leg, just past the crosswalk (S5: 13.5 m van screen)
    # (placement criterion, independent of any method's result: the screen starts at the crosswalk edge,
    #  so the ego sees the crosswalk but not the sidewalk behind the vans)
    occ.append(dict(tag="van", blueprint="vehicle.mercedes.sprinter",
                    **pose_on_lane(m, (-52.3, 41.1), lateral=0.6)))       # rear bumper at the crosswalk edge (y = 38)
    occ.append(dict(tag="van2", blueprint="vehicle.volkswagen.t2_2021",
                    **pose_on_lane(m, (-52.3, 46.9), lateral=0.6)))
    if bus:
        # bus waiting at E's stop line (S6: bus 10-22 m up E's approach), centre ~25 m upstream of E's CP
        occ.append(dict(tag="bus", blueprint="vehicle.mitsubishi.fusorosa",
                        **pose_on_lane(m, (-41.8, 49.5), lateral=0.3)))
    return dict(variant=variant, map="Town10HD", d_max=D_MAX, cp_half=CP_HALF, ego=ego,
                streams=[E, O, P], occluders=occ, side_traffic=alleys)


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    m = load_map()
    for v in ("V1", "V2", "V3"):
        sc = build(v, m)
        (OUT / f"{v}.json").write_text(json.dumps(sc))
        e = sc["ego"]
        print(f"{v}: ego s in [{e['s_start']:.1f}, {e['s_exit']:.1f}], junction exit s={e['s_junction_exit']:.1f}; "
              + "; ".join(f"{st['name']} s_cp={st['s_cp']:.1f} cp=({st['cp_xy'][0]:.1f},{st['cp_xy'][1]:.1f})"
                          + "".join(f" +{f['name']}@d={f['join']}" for f in st["feeders"]) for st in sc["streams"])
              + "; occluders " + ", ".join(f"{o['tag']}({o['x']:.1f},{o['y']:.1f},{o['yaw']:.0f})" for o in sc["occluders"]))


if __name__ == "__main__":
    main()
