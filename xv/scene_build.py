"""Scenes of the study (Town10HD junction 189), offline from the cached OpenDRIVE.

Each variant holds two candidate ego maneuvers that share the approach lane (westbound inner lane):

  left      unprotected left turn into the south leg (the scene of xr.scene_build, unchanged):
            E cross traffic from the left, O oncoming through traffic, P pedestrians at the exit crosswalk
  straight  through the junction to the west leg:
            Es cross traffic from the left (same lanes as E, conflict point on the straight path),
            N  cross traffic from the right (southbound from the north leg, hidden by the corner building)

Only crossing conflicts are modelled (a merge behind the ego is left to car following).
Variants as before: V1 base, V2 + bus at E's stop line, V3 = V2 + hidden side entries.

    python -m xv.scene_build        (carlaAir env; no simulator needed)
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from xr import scene_build as S

OUT = Path(__file__).resolve().parent.parent / "experiments" / "r1_final" / "scenes"


def build_ego_straight(m) -> dict:
    w_app = m.get_waypoint(S.loc(-20.0, 16.6))
    j = next(w.get_junction() for w in m.generate_waypoints(2.0) if w.is_junction and w.get_junction().id == S.JUNCTION_ID)
    cur = w_app
    while not cur.is_junction:
        cur = cur.next(0.5)[0]
    entry = cur.previous(0.5)[0]
    straight = [b for b in entry.next(1.0)
                if abs(S.ang(S.yaw_of(S.walk(b, 60.0, True)[-1]) - S.yaw_of(entry))) < 20]
    assert straight
    thru = S.walk(straight[0], 80.0, True)
    up = S.walk(entry, S.S0_BEFORE_ENTRY + S.RUNUP_M + 5.0, False)[::-1]
    path = S.resample(np.vstack([S.wp_xyz(up), S.wp_xyz(thru)[1:]]), 1.0)
    seg = np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1)
    s_abs = np.r_[0.0, np.cumsum(seg)]
    e_xy = np.array([entry.transform.location.x, entry.transform.location.y])
    s = s_abs - (s_abs[np.argmin(np.linalg.norm(path[:, :2] - e_xy, axis=1))] - S.S0_BEFORE_ENTRY)
    exit_wp = next(w for w in thru[1:] if not w.is_junction)
    x_xy = np.array([exit_wp.transform.location.x, exit_wp.transform.location.y])
    s_jexit = s[np.argmin(np.linalg.norm(path[:, :2] - x_xy, axis=1))]
    head = np.unwrap(np.arctan2(np.gradient(path[:, 1]), np.gradient(path[:, 0])))
    kappa = np.abs(np.gradient(head) / np.maximum(np.gradient(s), 1e-6))
    kappa = np.convolve(kappa, np.ones(5) / 5.0, mode="same")
    jb = j.bounding_box
    return dict(path_xyz=path.round(4).tolist(), s=s.round(4).tolist(), heading=head.round(5).tolist(),
                kappa=kappa.round(5).tolist(), s_entry=float(S.S0_BEFORE_ENTRY), s_junction_exit=float(s_jexit),
                s_exit=float(s_jexit + S.EXIT_AFTER_JUNCTION), s_start=float(s[0]), lane_entry_xy=e_xy.round(3).tolist(),
                junction=dict(id=S.JUNCTION_ID, cx=jb.location.x, cy=jb.location.y, ex=jb.extent.x, ey=jb.extent.y))


def chain_straight(m, lane_xy, through_len: float, length: float) -> np.ndarray:
    """Like xr.scene_build.chain_upstream, but at a split the downstream walk takes the branch whose heading
    25 m further on is closest to the lane's heading (all branches start with the same heading)."""
    w = m.get_waypoint(S.loc(*lane_xy))
    y0 = S.yaw_of(w)
    fwd = S.walk(w, through_len, True, prefer=lambda b: abs(S.ang(S.yaw_of(S.walk(b, 25.0, True)[-1]) - y0)))
    back = S.walk(w, length, False, prefer=lambda b: abs(S.ang(S.yaw_of(S.walk(b, 25.0, False)[-1]) - y0)))
    return np.vstack([S.wp_xyz(fwd)[::-1], S.wp_xyz(back)[1:]])


LEGACY = {"V1": "V1", "V2": "V2", "V3": "V3", "V4": "V2"}     # V4 = V2 without the truck (only E is hidden)


def build(variant: str, m=None) -> dict:
    m = m or S.load_map()
    left = S.build(LEGACY[variant], m)               # ego, [E, O, P], occluders, side_traffic
    left["variant"] = variant
    if variant == "V4":
        left["occluders"] = [o for o in left["occluders"] if o["tag"] != "truck"]
    # a bus halted at the far-side kerb of the north leg hides the approach from the right (straight maneuver)
    left["occluders"].append(dict(tag="busN", blueprint="vehicle.mitsubishi.fusorosa",
                                  **S.pose_on_lane(m, (-41.8, -9.0), lateral=0.3)))
    ego_s = build_ego_straight(m)
    e_poly = chain_straight(m, (-45.3, 60.0), through_len=110.0, length=170.0)
    n_poly = chain_straight(m, (-48.8, -10.0), through_len=110.0, length=170.0)
    Es = S.stream_from_poly("Es", "car", e_poly, ego_s, 6.0, 12.0, (7.0, 11.0), "cross traffic from the left")
    N = S.stream_from_poly("N", "car", n_poly, ego_s, 6.0, 12.0, (7.0, 11.0), "cross traffic from the right")
    # the north approach is fed by a T-junction: the main chain follows one branch, the other is a side entry
    try:
        N["feeders"].append(S.feeder("N-side", N, S.o_side_branch(m, (-48.8, -10.0)), vmax=8.0, v_true=(4.0, 7.0)))
    except Exception as exc:                          # no second branch within reach: no feeder
        print("  N: no side branch:", exc)
    if variant == "V3":
        e_alley = np.array([[-45.3, 70.0, Es["cells"][0][2]], [20.0, 70.0, Es["cells"][0][2]]])
        Es["feeders"].append(S.feeder("Es-alley", Es, e_alley, vmax=8.0, v_true=(4.0, 7.0)))
    return dict(variant=variant, map="Town10HD", d_max=S.D_MAX, cp_half=S.CP_HALF, occluders=left["occluders"],
                side_traffic=left["side_traffic"],
                routes=dict(left=dict(ego=left["ego"], streams=left["streams"]),
                            straight=dict(ego=ego_s, streams=[Es, N])))


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    m = S.load_map()
    for v in ("V1", "V2", "V3", "V4"):
        sc = build(v, m)
        (OUT / f"{v}.json").write_text(json.dumps(sc))
        for rn, r in sc["routes"].items():
            e = r["ego"]
            print(f"{v}/{rn}: s in [{e['s_start']:.1f}, {e['s_exit']:.1f}], junction exit {e['s_junction_exit']:.1f}; "
                  + "; ".join(f"{st['name']} s_cp={st['s_cp']:.1f} cp=({st['cp_xy'][0]:.1f},{st['cp_xy'][1]:.1f})"
                              + "".join(f" +{f['name']}@{f['join']}" for f in st["feeders"]) for st in r["streams"]))


if __name__ == "__main__":
    main()
