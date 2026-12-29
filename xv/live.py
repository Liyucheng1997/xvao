"""CARLA-Air episode runner of the study (see experiments/r1_final/DESIGN.md).

Same simulator setup as ``xr.live`` (physics, sensors, ray casting, UAV kinematics, traffic placement);
the decision layer is ``xv.core``: sound clearance certificate, tracked road users, candidate maneuvers
(routes), all UAV policies, information-gain bookkeeping.

Shared by every method (fairness contract):
  physics   toyota.prius, factory physics, 3.125 ms vehicle sub-step (16 per 0.05 s tick)
  ego       xv.core ground policy (10 Hz) -> feed-forward + PI pedal, pure-pursuit steering (20 Hz)
  sensing   2 Hz; ego: 360 deg, 50 m, roof 1.9 m; UAV: nadir camera at 50 m AGL (FOV 48.4 deg, 22 m ground
            radius); line of sight by world.cast_ray against the full 3-D scene; no artificial delay
  UAV       15 m/s, 5 m/s^2 point kinematics, pose mirrored to the AirSim multirotor
  traffic   hidden road users move at constant speed along their lane polylines
Only the UAV target policy differs between methods.
"""

from __future__ import annotations

import json
import math
import time

import numpy as np

from xr import live as XL
from xr.live import (CELL_TOL, CTRL_EVERY, DT_SIM, EGO_SENSOR_H, NEAR_EGO, SENSE_EVERY, SUBSTEP_DT, T_END, TARGET_H,
                     UAV_ALT, StreamGeo, obb_corners, poly_gap, _img_np)
from xv import core as C
from xv.scene import EGO_RANGE, build_world, load_js, vis_cache

XL.UGV_RANGE = UGV_RANGE = EGO_RANGE      # also used by the base class (actor_visible)


class LiveScene(XL.LiveScene):
    def __init__(self, variant: str, host: str = "127.0.0.1", port: int = 2000, airsim_port: int = 41451,
                 use_airsim: bool = True):
        import carla

        self.carla = carla
        self.variant = variant
        self.js = load_js(variant)
        self.world_model, geo, self.cellz = build_world(self.js)
        self.geo = {n: StreamGeo(n, g["kind"], g["main"], g["down"], g["feeders"]) for n, g in geo.items()}
        self.paths = {rn: (np.asarray(r["ego"]["path_xyz"], dtype=float), np.asarray(r["ego"]["s"], dtype=float))
                      for rn, r in self.js["routes"].items()}
        self.path, self.path_s = next(iter(self.paths.values()))
        self.client = carla.Client(host, port)
        self.client.set_timeout(60.0)
        self.world = self.client.get_world()
        assert self.world.get_map().name.split("/")[-1] == "Town10HD", self.world.get_map().name
        self.bp = self.world.get_blueprint_library()
        self.original_settings = self.world.get_settings()
        st = self.world.get_settings()
        st.synchronous_mode = True
        st.fixed_delta_seconds = DT_SIM
        st.substepping = True
        st.max_substep_delta_time = SUBSTEP_DT
        st.max_substeps = int(math.ceil(DT_SIM / SUBSTEP_DT - 1e-9))
        self.world.apply_settings(st)
        self._cleanup_strays()
        self.occluders = []
        for o in self.js["occluders"]:
            tf = carla.Transform(carla.Location(o["x"], o["y"], o["z"] + 0.05), carla.Rotation(yaw=o["yaw"]))
            a = self.world.spawn_actor(self.bp.find(o["blueprint"]), tf)
            a.set_simulate_physics(False)
            self.occluders.append((o["tag"], a))
        for _ in range(5):
            self.world.tick()
        self.air = None
        self.air_offset = None
        if use_airsim:
            self._init_airsim(airsim_port)
        self._vis_tables()

    # ---------------- ego visibility tables: every route path x every net
    def cells_visible(self, src_xyz, lane, idx, near: float) -> np.ndarray:
        L = self.carla.Location
        src = L(*map(float, src_xyz))
        z = self.cellz[lane.name]
        out = np.zeros(len(idx), dtype=bool)
        for k, i in enumerate(idx):
            dst = L(float(lane.xy[i, 0]), float(lane.xy[i, 1]), float(z[i] + TARGET_H))
            out[k] = self.ray_ok(src, dst, near, lambda p, d=dst: p.distance(d) <= CELL_TOL)
        return out

    def _vis_tables(self) -> None:
        W = self.world_model
        cache = vis_cache(self.js)
        legacy = bool(self.js.get("legacy"))
        key = (lambda rn, n: n) if legacy else (lambda rn, n: f"{rn}|{n}")
        need = [key(rn, n) for rn in W.routes for n in W.nets]
        if cache.exists():
            d = np.load(cache)
            if all(k in d for k in need):
                for rn, rt in W.routes.items():
                    rt.vis = {n: d[key(rn, n)] for n in W.nets}
                return
        t0 = time.time()
        out = {}
        for rn, rt in W.routes.items():
            path, ps = self.paths[rn]
            sg, pxy = rt.s_grid, rt.path_xy
            pz = np.interp(sg, ps, path[:, 2])
            for n, lane in W.nets.items():
                tab = np.zeros((len(sg), lane.n), dtype=bool)
                for i in range(len(sg)):
                    d = np.linalg.norm(lane.xy - pxy[i][None, :], axis=1)
                    idx = np.nonzero(d <= UGV_RANGE)[0]
                    if len(idx):
                        tab[i, idx] = self.cells_visible((pxy[i, 0], pxy[i, 1], pz[i] + EGO_SENSOR_H), lane, idx, near=0.3)
                out[key(rn, n)] = tab
                rt.vis[n] = tab
        cache.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(cache, **out)
        print(f"[{self.variant}] ego visibility tables built in {time.time() - t0:.1f} s -> {cache.name}", flush=True)

    # ---------------- one episode
    def run(self, method: str, seed: int, episode, overrides: dict | None = None, trace: bool = False,
            uav_fov_deg: float | None = None, uav_alt: float = UAV_ALT, log_every: int = 1) -> dict:
        carla = self.carla
        L = carla.Location
        W = self.world_model
        overrides = dict(overrides or {})
        r_plan = overrides.get("r_uav", C.R_UAV)
        if uav_fov_deg is None:          # camera cone matching the planner's footprint radius at 1 m target height
            uav_fov_deg = 2.0 * math.degrees(math.atan(r_plan / (uav_alt - TARGET_H)))
        v_uav = overrides.get("v_uav", C.V_UAV)
        pol = C.UavPolicy(W, method, seed, overrides)
        spec = C.POLICIES[method]
        uav_on, full = isinstance(spec, dict), spec == "full"
        tan_half = math.tan(math.radians(uav_fov_deg / 2.0))
        rt = W.routes[episode.route]
        self.path, self.path_s = self.paths[episode.route]
        actors, rows, trace_steps = [], [], []
        ego = None
        try:
            self._park_drone()
            ego = self._spawn_ego()
            actors.append(ego)
            ext = ego.bounding_box.extent
            front = float(ego.bounding_box.location.x + ext.x)
            agents = [C.Agent(a.lane, a.speed, a.d0, route=a.route) for a in episode.agents]
            ag_actors = []
            for ag in agents:
                kind = W.nets[ag.lane].kind
                bp = self.bp.find(XL.WALKER_BP if kind == "ped" else XL.CAR_BP)
                if bp.has_attribute("is_invincible"):
                    bp.set_attribute("is_invincible", "false")
                a = self.world.spawn_actor(bp, carla.Transform(L(0.0, 0.0, -80.0 - 5 * len(ag_actors))))
                a.set_simulate_physics(False)
                ag_actors.append(a)
                actors.append(a)
            self.world.tick()
            # -------- run-up to the measurement origin (not timed, no traffic, no sensing)
            s_meas, v_tgt, pedal_int, a_prev = float(self.path_s[0]) + front, 0.0, 0.0, 0.0
            for _ in range(int(40.0 / DT_SIM)):
                tf = ego.get_transform()
                vel = ego.get_velocity()
                v = math.hypot(vel.x, vel.y)
                xy = np.array([tf.location.x, tf.location.y])
                s_c, lat, _ = self._project(xy, s_meas - front)
                s_meas = s_c + front
                if s_meas >= 0.0:
                    break
                a_cmd = float(np.clip((min(C.V_NOM, float(rt.path_cap(np.array([max(s_meas, 0.0)]))[0])) - v) / 0.5,
                                      -C.A_COMF, C.A_ACC))
                v_tgt, pedal_int, ctrl_out = self._pedal(a_cmd, v, v_tgt, pedal_int)
                ctrl_out.steer = self._steer(xy, math.radians(tf.rotation.yaw), s_c, v)
                ego.apply_control(ctrl_out)
                self.world.tick()
            else:
                raise RuntimeError("run-up did not reach s = 0")
            self._place_agents(agents, ag_actors, 0.0)
            ego.apply_control(ctrl_out)
            self.world.tick()
            # -------- episode
            T = {n: np.zeros(st.n) for n, st in W.nets.items()}
            est = C.EgoState(s=s_meas, v=v, a=0.0, route=episode.route)
            uav = np.asarray(episode.uav0, dtype=float).copy()
            uav_v = np.zeros(2)
            target = uav.copy()
            uav_z = float(np.interp(0.0, self.path_s, self.path[:, 2])) + uav_alt
            uav_dist, plan_ms, exposure, creep = 0.0, [], 0.0, 0.0
            lane_ig = tr_ig = 0
            cross_t = float("nan")
            collided_with = set()
            min_gap = {i: np.inf for i in range(len(agents))}
            seen_last = {n: np.zeros(st.n, dtype=bool) for n, st in W.nets.items()}
            a_cmd = 0.0
            emergency_moving = False
            if full:
                for ag in agents:
                    ag.detected_at = 0.0
            self._set_drone(uav[0], uav[1], uav_z)
            if trace:
                self._trace_ego = ego
                cam = self._spawn_uav_camera(uav, uav_z, uav_fov_deg)
                actors.append(cam)
                actors.extend(getattr(self, "_extra_cams", []))
            n_steps = int(T_END / DT_SIM)
            for k in range(n_steps + 1):
                t = k * DT_SIM
                tf = ego.get_transform()
                vel = ego.get_velocity()
                acc = ego.get_acceleration()
                v = math.hypot(vel.x, vel.y)
                yaw = math.radians(tf.rotation.yaw)
                xy = np.array([tf.location.x, tf.location.y])
                s_c, lat, _ = self._project(xy, est.s - front)
                est.s, est.v = s_c + front, v
                # ---- sensing / world model / UAV planning (2 Hz)
                if k % SENSE_EVERY == 0:
                    src = (tf.location.x, tf.location.y, tf.location.z + EGO_SENSOR_H)
                    cam_xyz = (uav[0], uav[1], uav_z)

                    def cone(wx, wy, wz):
                        return math.hypot(wx - uav[0], wy - uav[1]) <= (uav_z - wz) * tan_half

                    for n, st in W.nets.items():
                        seen_e = np.zeros(st.n, dtype=bool)
                        seen_u = np.zeros(st.n, dtype=bool)
                        if not full:
                            d = np.linalg.norm(st.xy - xy[None, :], axis=1)
                            idx = np.nonzero(d <= UGV_RANGE)[0]
                            if len(idx):
                                seen_e[idx] = self.cells_visible(src, st, idx, near=NEAR_EGO)
                            if uav_on:
                                hz = (uav_z - (self.cellz[n] + TARGET_H)) * tan_half
                                idx = np.nonzero(np.linalg.norm(st.xy - uav[None, :], axis=1) <= hz)[0]
                                if len(idx):
                                    seen_u[idx] = self.cells_visible(cam_xyz, st, idx, near=1.0)
                        seen = np.ones(st.n, dtype=bool) if full else seen_e | seen_u
                        seen_last[n] = seen
                        for i_ag, ag in enumerate(agents):
                            if ag.lane != n or not np.isnan(ag.detected_at) or st.cell(ag.d(t), ag.route) is None:
                                continue
                            act = ag_actors[i_ag]
                            if self.actor_visible(src, act, NEAR_EGO) or (
                                    uav_on and self.actor_visible(cam_xyz, act, 1.0, cone=cone)):
                                ag.detected_at = t
                        if uav_on:
                            new = seen_u & ~seen_e & (T[n] <= t)
                            lane_ig += int(new.sum())
                            if W.route_of[n] == episode.route:
                                tr_ig += int((new & C.blocking(rt, st, T[n], est.s, est.v, t)).sum())
                        T[n] = C.update_T(st, T[n], seen, t)
                    pol.observe_scene(t, uav if uav_on else None, xy, r_plan)
                    if uav_on:
                        target, ms = pol.plan(T, t, est, agents, uav)
                        plan_ms.append(ms)
                    if trace:
                        img = getattr(self, "uav_last", None)
                        hook = getattr(self, "_trace_hook", None)
                        trace_steps.append(dict(uav_img=None if img is None else _img_np(img), t=t,
                                                extra=hook(t, src, cam_xyz) if hook else None, uav=uav.copy(),
                                                target=np.asarray(target).copy(), ego_s=est.s, ego_xy=xy.copy(),
                                                T={n: a.copy() for n, a in T.items()},
                                                seen={n: a.copy() for n, a in seen_last.items()},
                                                agents=[(ag.lane, ag.route, ag.d(t), ag.detected_at) for ag in agents]))
                # ---- metrics at time t
                ego_box = obb_corners(xy[0] + math.cos(yaw) * ego.bounding_box.location.x,
                                      xy[1] + math.sin(yaw) * ego.bounding_box.location.x, yaw, ext.x, ext.y)
                for i_ag, act in enumerate(ag_actors):
                    atf = act.get_transform()
                    if atf.location.z < -10:
                        continue
                    ab = act.bounding_box
                    ayaw = math.radians(atf.rotation.yaw)
                    box = obb_corners(atf.location.x + math.cos(ayaw) * ab.location.x,
                                      atf.location.y + math.sin(ayaw) * ab.location.x, ayaw, ab.extent.x, ab.extent.y)
                    g = poly_gap(ego_box, box)
                    min_gap[i_ag] = min(min_gap[i_ag], g)
                    if g <= 0.0:
                        collided_with.add(i_ag)
                Tb = {st.name: T[st.name][None, :] for st in rt.lanes}
                if C.exposed(rt, Tb, np.array([est.s]), np.array([est.v]), t)[0]:
                    exposure += DT_SIM
                if v < 1.5:
                    creep += DT_SIM
                if est.s >= rt.s_exit and np.isnan(cross_t):
                    cross_t = t
                if trace and getattr(self, "_tick_hook", None):
                    self._tick_hook(t, k, (tf.location.x, tf.location.y, tf.location.z, yaw), (uav[0], uav[1], uav_z),
                                    [(ag.lane, ag.route, ag.d(t), ag.detected_at) for ag in agents])
                if k % log_every == 0:
                    rows.append(dict(t=t, s=est.s, v=v, a_meas=acc.x * math.cos(yaw) + acc.y * math.sin(yaw),
                                     a_cmd=a_cmd, x=xy[0], y=xy[1], yaw=yaw, lat_err=lat, uav_x=uav[0], uav_y=uav[1],
                                     tgt_x=float(target[0]), tgt_y=float(target[1]), hard=int(est.hard)))
                if not np.isnan(cross_t) or k == n_steps:
                    break
                # ---- ego decision (10 Hz) and actuation (20 Hz)
                if k % CTRL_EVERY == 0:
                    est.a = a_prev if v > 0.5 else max(a_prev, 0.0)
                    a_cmd = C.ego_accel(W, est, T, agents, t)
                    a_prev = a_cmd
                    emergency_moving = emergency_moving or (a_cmd < -C.A_COMF - 1e-6 and v >= 1.0)
                v_tgt, pedal_int, ctrl_out = self._pedal(a_cmd, v, v_tgt, pedal_int)
                ctrl_out.steer = self._steer(xy, yaw, est.s - front, v)
                ego.apply_control(ctrl_out)
                # ---- UAV kinematics (speed and acceleration limited) towards the target
                if uav_on:
                    d_vec = np.asarray(target) - uav
                    dist = float(np.linalg.norm(d_vec))
                    v_des = (d_vec / max(dist, 1e-9)) * min(v_uav, math.sqrt(2.0 * C.UAV_ACC * dist)) if dist > 1e-3 else np.zeros(2)
                    dv = v_des - uav_v
                    dvn = float(np.linalg.norm(dv))
                    if dvn > C.UAV_ACC * DT_SIM:
                        dv *= C.UAV_ACC * DT_SIM / dvn
                    uav_v = uav_v + dv
                    step = uav_v * DT_SIM
                    uav = uav + step
                    uav_dist += float(np.linalg.norm(step))
                    self._set_drone(uav[0], uav[1], uav_z)
                    if trace:
                        cam.set_transform(carla.Transform(L(float(uav[0]), float(uav[1]), float(uav_z - 0.5)),
                                                          carla.Rotation(pitch=-90.0, yaw=-90.0)))
                self._place_agents(agents, ag_actors, t + DT_SIM)
                self.world.tick()
            # -------- metrics
            tt = np.array([r["t"] for r in rows])
            vv = np.array([r["v"] for r in rows])
            acmd = np.array([r["a_cmd"] for r in rows])
            a_raw = np.gradient(vv, tt) if len(tt) > 2 else np.zeros_like(vv)
            w = max(1, int(round(0.5 / DT_SIM / log_every)))
            a_f = np.convolve(a_raw, np.ones(w) / w, mode="same")
            jerk = np.gradient(a_f, tt) if len(tt) > 2 else np.zeros_like(vv)
            # moving-phase peak deceleration: 0.2 s central difference of the measured speed, samples with v >= 1 m/s
            h = max(1, int(round(0.1 / DT_SIM / log_every)))
            a_c = np.full_like(vv, np.nan)
            if len(vv) > 2 * h:
                a_c[h:-h] = (vv[2 * h:] - vv[:-2 * h]) / (tt[2 * h:] - tt[:-2 * h])
            mov = (vv >= 1.0) & np.isfinite(a_c)
            row = dict(variant=self.variant, route=episode.route, method=method, seed=seed, config=episode.config,
                       cross_time_s=cross_t if not np.isnan(cross_t) else T_END, completed=int(not np.isnan(cross_t)),
                       exposure_s=exposure, collision=int(len(collided_with) > 0),
                       min_gap_m=float(min(min_gap.values())) if min_gap else float("nan"),
                       max_decel_mov=float(max(0.0, -a_c[mov].min())) if mov.any() else 0.0,
                       max_decel_cmd=float(max(0.0, -acmd.min())), emergency=int(emergency_moving),
                       acc_rms=float(np.sqrt(np.mean(a_f ** 2))), jerk_rms=float(np.sqrt(np.mean(jerk ** 2))),
                       creep_s=creep, stopped_s=float((vv < 0.3).sum() * DT_SIM * log_every),
                       lane_ig=lane_ig, tr_ig=tr_ig, scene_ig=pol.scene_ig, uav_dist_m=uav_dist,
                       plan_ms_med=float(np.median(plan_ms)) if plan_ms else 0.0,
                       plan_ms_p95=float(np.percentile(plan_ms, 95)) if plan_ms else 0.0,
                       lat_err_rms=float(np.sqrt(np.mean(np.array([r["lat_err"] for r in rows]) ** 2))))
            row["agents"] = json.dumps([dict(lane=ag.lane, route=ag.route, speed=ag.speed, d0=ag.d0,
                                             arrival=ag.d0 / ag.speed, detected=ag.detected_at, min_gap=min_gap[i],
                                             collided=int(i in collided_with)) for i, ag in enumerate(agents)])
            row["_log"] = rows
            if trace:
                row["_trace"] = trace_steps
            return row
        finally:
            for a in actors:
                if a.type_id.startswith("sensor."):
                    try:
                        a.stop()
                    except Exception:
                        pass
            for a in actors:
                try:
                    a.destroy()
                except Exception:
                    pass
            self._park_drone()
            self.world.tick()
