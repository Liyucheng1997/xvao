"""2-D reference simulator on the CARLA scene geometry (ideal ego, disc UAV footprint, no 3-D occlusion of the UAV).

Same world model, ground policy, UAV policies, traffic and seeds as the CARLA-Air runner (``xv.live``);
only the physics and the sensing are idealised. Used for design checks, dense sweeps and as the
cross-platform reference.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from xv import core as C

EGO_LEN = 4.5


@dataclass
class Episode:
    seed: int
    route: str
    config: str
    agents: list
    uav0: np.ndarray


def make_episode(world: C.World, seed: int, route: str = "left", p_traffic: float = 0.5,
                 uav_start: tuple = (5.0, 20.0), arr_shift: float = 0.0) -> Episode:
    """Traffic and UAV start of a seed (shared by all methods: paired design). Random streams as in xr.core."""
    rt = world.routes[route]
    rng = np.random.default_rng(515_000 + seed)
    agents, config = [], ""
    for st in rt.lanes:
        if rng.random() < p_traffic:
            v = float(rng.uniform(*st.v_true))
            arr = st.s_cp / 6.0 + float(rng.uniform(-2.5, 2.5)) + arr_shift
            agents.append(C.Agent(st.name, v, v * max(arr, 0.5)))
            config += st.name
    ang = rng.uniform(0, 2 * np.pi)
    uav0 = rt.ego_xy(0.0)[0] + rng.uniform(*uav_start) * np.array([np.cos(ang), np.sin(ang)])
    rng2 = np.random.default_rng(616_000 + seed)
    for st in rt.lanes:
        for k, f in enumerate(st.feeders):
            if rng2.random() < 0.35 and world.side_traffic:
                v = float(rng2.uniform(*f["v_true"]))
                arr = st.s_cp / 6.0 + float(rng2.uniform(-2.5, 2.5)) + arr_shift
                agents.append(C.Agent(st.name, v, v * max(arr, 0.5), route=k))
                config += st.name.lower()
    return Episode(seed, route, config or "none", agents, uav0)


def run_episode(world: C.World, method: str, ep: Episode, overrides: dict | None = None, t_end: float = 45.0) -> dict:
    overrides = overrides or {}
    r_seen = overrides.get("r_uav", C.R_UAV)
    v_uav = overrides.get("v_uav", C.V_UAV)
    pol = C.UavPolicy(world, method, ep.seed, overrides)
    spec = C.POLICIES[method]
    uav_on, full = isinstance(spec, dict), spec == "full"
    rt = world.routes[ep.route]
    agents = [C.Agent(a.lane, a.speed, a.d0, route=a.route) for a in ep.agents]
    T = {n: np.zeros(st.n) for n, st in world.nets.items()}
    ego = C.EgoState(route=ep.route)
    uav, target, uav_v = ep.uav0.copy(), ep.uav0.copy(), np.zeros(2)
    uav_dist, plan_ms, exposure, creep = 0.0, [], 0.0, 0.0
    lane_ig = tr_ig = 0
    dec_mov = 0.0
    cross_t, collided = float("nan"), False
    if full:
        for ag in agents:
            ag.detected_at = 0.0
    n_ticks = int(round(C.TICK / C.DT))
    for i in range(int(t_end / C.DT)):
        t = i * C.DT
        if i % n_ticks == 0:
            i_s = int(rt.idx(ego.s))
            for n, st in world.nets.items():
                seen_e = rt.vis[n][i_s]
                seen_u = np.sum((st.xy - uav[None, :]) ** 2, axis=1) <= r_seen ** 2 if uav_on else np.zeros(st.n, bool)
                seen = np.ones(st.n, dtype=bool) if full else seen_e | seen_u
                for ag in agents:
                    if ag.lane == n and np.isnan(ag.detected_at):
                        c = st.cell(ag.d(t), ag.route)
                        if c is not None and seen[c]:
                            ag.detected_at = t
                if uav_on:
                    new = seen_u & ~seen_e & (T[n] <= t)
                    lane_ig += int(new.sum())
                    if world.route_of[n] == ep.route:
                        tr_ig += int((new & C.blocking(rt, st, T[n], ego.s, ego.v, t)).sum())
                T[n] = C.update_T(st, T[n], seen, t)
            pol.observe_scene(t, uav if uav_on else None, rt.ego_xy(ego.s)[0], r_seen)
            if uav_on:
                target, ms = pol.plan(T, t, ego, agents, uav)
                plan_ms.append(ms)
        if uav_on:                                     # speed- and acceleration-limited, as in the CARLA runner
            d_vec = target - uav
            dist = float(np.linalg.norm(d_vec))
            v_des = d_vec / max(dist, 1e-9) * min(v_uav, np.sqrt(2.0 * C.UAV_ACC * dist)) if dist > 1e-3 else np.zeros(2)
            dv = v_des - uav_v
            dvn = float(np.linalg.norm(dv))
            if dvn > C.UAV_ACC * C.DT:
                dv = dv * (C.UAV_ACC * C.DT / dvn)
            uav_v = uav_v + dv
            uav = uav + uav_v * C.DT
            uav_dist += float(np.linalg.norm(uav_v)) * C.DT
        C.ego_step(world, ego, T, agents, t)
        if ego.v >= 1.0:
            dec_mov = max(dec_mov, -ego.a)
        if ego.v < 1.5:
            creep += C.DT
        Tb = {st.name: T[st.name][None, :] for st in rt.lanes}
        if C.exposed(rt, Tb, np.array([ego.s]), np.array([ego.v]), t)[0]:
            exposure += C.DT
        for ag in agents:
            st = world.nets[ag.lane]
            a, b = rt.zone[ag.lane]                     # both inside the conflict area (without its buffers)
            if -(st.ext_dn - C.BUF) <= ag.d(t) <= st.ext_up - C.BUF and a + C.BUF < ego.s < b - C.BUF:
                collided = True
        if ego.s >= rt.s_exit:
            cross_t = t
            break
    return {"variant": world.variant, "route": ep.route, "method": method, "seed": ep.seed, "config": ep.config,
            "cross_time_s": cross_t if not np.isnan(cross_t) else t_end, "completed": int(not np.isnan(cross_t)),
            "exposure_s": exposure, "collision": int(collided), "max_decel_mov": dec_mov,
            "emergency": int(ego.emergency), "creep_s": creep, "lane_ig": lane_ig, "tr_ig": tr_ig,
            "scene_ig": pol.scene_ig, "uav_dist_m": uav_dist,
            "plan_ms_med": float(np.median(plan_ms)) if plan_ms else 0.0}
