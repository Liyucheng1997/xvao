"""CARLA-Air episode runner for the crossroad (first version; ``xv.live`` builds on it).

One ``LiveScene`` per variant keeps the simulator connection, the parked
occluders and the ego-visibility table; ``run`` plays one (method, control law,
seed) episode and returns the metrics row (and, with ``trace``, the full log).

Shared by every method (fairness contract):
  physics   toyota.prius with factory physics, 3.125 ms vehicle sub-step (16 per tick)
            (full brake ~6.4 m/s^2)
  ego       xr.core speed law + yield logic -> acceleration command (10 Hz) ->
            feed-forward + PI pedal, pure-pursuit steering (20 Hz)
  sensing   2 Hz; ego: 360 deg, 50 m, roof 1.9 m; UAV: nadir camera at 50 m AGL,
            FOV 48.4 deg (22 m ground radius at 1 m); visibility by world.cast_ray
            against the full 3-D scene; no artificial delay
  UAV       15 m/s, 5 m/s^2 point kinematics, pose mirrored to the AirSim multirotor
  traffic   hidden road users move at constant speed along their lane polylines
Only the UAV target policy differs between methods.
"""

from __future__ import annotations

import hashlib
import json
import math
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from xr import core as C

HERE = Path(__file__).resolve().parent
EXP = HERE.parent / "experiments" / "r1_crossroad"

import os
DEBUG = bool(os.environ.get("XR_DEBUG"))


def dbg(*a):
    if DEBUG:
        print("[dbg]", *a, flush=True)


DT_SIM = 0.05                 # simulator step
CTRL_EVERY = 2                # 10 Hz ego decision (core.DT = 0.1)
SENSE_EVERY = 10              # 2 Hz sensing / UAV planning (core.TICK = 0.5)
T_END = 45.0
SUBSTEP_DT = 0.003125          # 16 sub-steps per 0.05 s tick (CARLA allows at most 16)
EGO_BP = "vehicle.toyota.prius"   # factory physics (no apply_physics_control: it crashes this build)
CAR_BP = "vehicle.lincoln.mkz_2020"
WALKER_BP = "walker.pedestrian.0001"
EGO_SENSOR_H = 1.9
UGV_RANGE = 50.0
NEAR_EGO = 2.6                # ignore ray hits this close to the ego sensor (own body)
UAV_ALT = 50.0
UAV_FOV_DEG = 48.4            # tan(24.2 deg) * 49 m = 22.0 m ground radius at 1 m target height
UAV_ACC = 5.0
DRONE_PARK = (5.0, -25.0, 60.0)   # above the NE building block, far from every route: an idle AirSim
                                  # drone falls under gravity and must not land on a road
TARGET_H = 1.0                # height of the road-cell sample point
CELL_TOL = 1.5                # a ray "reaches" a cell if its first occluding hit is within this of the point
NON_OCCLUDING = {"NONE", "None", "Poles", "TrafficSigns", "TrafficLight", "Roads", "RoadLines", "Sidewalks",
                 "Ground", "Terrain", "Sky", "Water", "RailTrack"}
# longitudinal actuator model of the Prius (identified from constant-pedal step tests):
#   throttle u: a ~ 3.0 u - 0.09 v ;  brake b: a ~ -6.3 b - 0.09 v   (v >= 1 m/s, gear locked, single-speed)
K_THR, K_BRK, K_DRAG = 3.0, 6.3, 0.09
KP_V, KI_V = 0.25, 0.10


def _img_np(img) -> np.ndarray:
    a = np.frombuffer(img.raw_data, dtype=np.uint8).reshape(img.height, img.width, 4)[:, :, :3][:, :, ::-1]
    return a[::2, ::2].copy()


# ---------------------------------------------------------------- geometry helpers

def _poly_at(poly: np.ndarray, cum: np.ndarray, d: float):
    """Point and heading at arc length d along polyline poly (N,3)."""
    d = float(np.clip(d, 0.0, cum[-1]))
    k = int(min(np.searchsorted(cum, d, side="right") - 1, len(poly) - 2))
    f = (d - cum[k]) / max(cum[k + 1] - cum[k], 1e-9)
    p = poly[k] + f * (poly[k + 1] - poly[k])
    return p, poly[k + 1] - poly[k]


def _cum(poly: np.ndarray) -> np.ndarray:
    return np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(poly[:, :2], axis=0), axis=1))]


def obb_corners(x, y, yaw, hl, hw) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[x + c * dx - s * dy, y + s * dx + c * dy] for dx, dy in ((hl, hw), (-hl, hw), (-hl, -hw), (hl, -hw))])


def obb_overlap(a: np.ndarray, b: np.ndarray) -> bool:
    for poly in (a, b):
        for i in range(4):
            e = poly[(i + 1) % 4] - poly[i]
            n = np.array([-e[1], e[0]])
            pa, pb = a @ n, b @ n
            if pa.max() < pb.min() or pb.max() < pa.min():
                return False
    return True


def poly_gap(a: np.ndarray, b: np.ndarray) -> float:
    if obb_overlap(a, b):
        return 0.0
    best = np.inf
    for P, Q in ((a, b), (b, a)):
        for p in P:
            for i in range(4):
                q0, q1 = Q[i], Q[(i + 1) % 4]
                e = q1 - q0
                t = np.clip(np.dot(p - q0, e) / max(np.dot(e, e), 1e-12), 0.0, 1.0)
                best = min(best, float(np.linalg.norm(p - (q0 + t * e))))
    return best


# ---------------------------------------------------------------- scene data

@dataclass
class StreamGeo:
    """Placement geometry of one stream (main chain, downstream continuation, feeders)."""
    name: str
    kind: str
    main: np.ndarray          # (D_MAX+1, 3): cell d at d m upstream of the CP
    down: np.ndarray          # (K, 3): from the CP downstream
    feeders: list             # list of (join, cells (L,3))
    main_cum: np.ndarray = field(default=None)
    down_cum: np.ndarray = field(default=None)

    def __post_init__(self):
        self.main_cum = _cum(self.main)
        self.down_cum = _cum(self.down)

    def place(self, r: float, route: int):
        """World (x, y, z, yaw_rad) of a road user at graph distance r on route, or None if off-map."""
        if r < 0.0:
            if -r > self.down_cum[-1]:
                return None
            p, dvec = _poly_at(self.down, self.down_cum, -r)
            return p[0], p[1], p[2], math.atan2(dvec[1], dvec[0])
        if route < 0 or r <= self.feeders[route][0] + 0.5:
            if r > self.main_cum[-1]:
                return None
            p, dvec = _poly_at(self.main, self.main_cum, r)
            return p[0], p[1], p[2], math.atan2(-dvec[1], -dvec[0])
        join, cells = self.feeders[route]
        f = r - join - 1.0
        if f > len(cells) - 1:
            return None
        poly = np.vstack([self.main[join], cells])
        p, dvec = _poly_at(poly, _cum(poly), f + 1.0)
        return p[0], p[1], p[2], math.atan2(-dvec[1], -dvec[0])


def load_scene(variant: str) -> dict:
    return json.loads((EXP / "scenes" / f"{variant}.json").read_text())


def core_scene(js: dict) -> tuple[C.Scene, dict, np.ndarray]:
    """xr.core Scene (without the ego visibility table) + stream geometry + cell z values."""
    lanes, geo, cellz = [], {}, {}
    for st in js["streams"]:
        main = np.asarray(st["cells"], dtype=float)
        feeders = [dict(name=f["name"], join=int(f["join"]), xy=np.asarray(f["cells"])[:, :2], vmax=float(f["vmax"]),
                        v_true=tuple(f["v_true"])) for f in st["feeders"]]
        net = C.Net(st["name"], st["kind"], float(st["vmin"]), float(st["vmax"]), float(st["s_cp"]), main[:, :2],
                    feeders, label=st["label"], v_true=tuple(st["v_true"]))
        lanes.append(net)
        geo[st["name"]] = StreamGeo(st["name"], st["kind"], main, np.asarray(st["down"], dtype=float),
                                    [(int(f["join"]), np.asarray(f["cells"], dtype=float)) for f in st["feeders"]])
        cellz[st["name"]] = np.concatenate([main[:, 2]] + [np.asarray(f["cells"])[:, 2] for f in st["feeders"]])
    e = js["ego"]
    path = np.asarray(e["path_xyz"], dtype=float)
    s = np.asarray(e["s"], dtype=float)
    kappa = np.asarray(e["kappa"], dtype=float)
    s_grid = np.arange(0.0, e["s_exit"] + 10.0 + 1e-9, 0.5)
    pxy = np.stack([np.interp(s_grid, s, path[:, 0]), np.interp(s_grid, s, path[:, 1])], axis=1)
    cap_full = C.curvature_cap(s, kappa)
    cap = np.interp(s_grid, s, cap_full)
    j = e["junction"]
    sc = C.Scene(js["variant"], lanes, s_grid, pxy, cap, float(e["s_exit"]), np.array([j["cx"], j["cy"]]))
    return sc, geo, cellz


# ---------------------------------------------------------------- the runner

class LiveScene:
    def __init__(self, variant: str, host: str = "127.0.0.1", port: int = 2000, airsim_port: int = 41451,
                 use_airsim: bool = True):
        import carla  # noqa: F401  (imported lazily so the module is importable offline)

        self.carla = carla
        self.variant = variant
        self.js = load_scene(variant)
        self.sc, self.geo, self.cellz = core_scene(self.js)
        e = self.js["ego"]
        self.path = np.asarray(e["path_xyz"], dtype=float)
        self.path_s = np.asarray(e["s"], dtype=float)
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
        self.sc.vis = self._ego_vis_table()

    # ---------------- setup helpers
    def _cleanup_strays(self):
        """Remove actors left by an interrupted run (everything except the AirSim drone, sensors kept by CARLA)."""
        for a in self.world.get_actors():
            tid = a.type_id
            if tid.startswith(("vehicle.", "walker.")) and "drone" not in tid and "airsim" not in tid:
                a.destroy()
            elif tid.startswith("sensor.camera") or tid.startswith("sensor.other.collision"):
                a.destroy()
        self.world.tick()

    def _init_airsim(self, port: int):
        import airsim

        self.airsim = airsim
        self.air = airsim.MultirotorClient(port=port, timeout_value=10)
        self.air.confirmConnection()
        drone = None
        for _ in range(20):
            for a in self.world.get_actors():
                if "airsim" in a.type_id.lower() or "drone" in a.type_id.lower():
                    drone = a
                    break
            if drone is not None:
                break
            self.world.tick()
        if drone is None:
            print("[warn] AirSim drone actor not found: UAV pose will not be mirrored")
            self.air = None
            return
        loc = drone.get_location()
        pos = self.air.simGetVehiclePose().position
        self.air_offset = np.array([pos.x_val - loc.x, pos.y_val - loc.y, pos.z_val + loc.z])
        self._park_drone()
        for _ in range(5):
            self.world.tick()

    def _park_drone(self):
        self._set_drone(*DRONE_PARK)

    def _set_drone(self, x, y, z, yaw=0.0):
        if self.air is None:
            return
        ned = np.array([x, y, -z]) + self.air_offset
        self.air.simSetVehiclePose(self.airsim.Pose(self.airsim.Vector3r(*map(float, ned)),
                                                    self.airsim.to_quaternion(0.0, 0.0, float(yaw))), True)

    # ---------------- ray casting
    def ray_ok(self, src, dst, near: float, accept) -> bool:
        hits = self.world.cast_ray(src, dst)
        if not hits:
            return True
        best = None
        for h in hits:
            if str(h.label) in NON_OCCLUDING:
                continue
            d = src.distance(h.location)
            if d < near:
                continue
            if best is None or d < best[0]:
                best = (d, h)
        if best is None:
            return True
        return bool(accept(best[1].location))

    def cells_visible(self, src_xyz, lane: C.Net, idx: np.ndarray, near: float) -> np.ndarray:
        L = self.carla.Location
        src = L(*map(float, src_xyz))
        z = self.cellz[lane.name]
        out = np.zeros(len(idx), dtype=bool)
        for k, i in enumerate(idx):
            dst = L(float(lane.xy[i, 0]), float(lane.xy[i, 1]), float(z[i] + TARGET_H))
            out[k] = self.ray_ok(src, dst, near, lambda p, d=dst: p.distance(d) <= CELL_TOL)
        return out

    def _ego_vis_table(self) -> dict:
        """Ego's own view from every s-grid point (static scene incl. parked occluders), cached on disk."""
        tag = "_".join(sorted(f"{o['tag']}{o['x']:.1f}{o['y']:.1f}" for o in self.js["occluders"]))
        cache = EXP / "cache" / f"egovis_{self.variant}_{hashlib.sha1(tag.encode()).hexdigest()[:10]}.npz"
        names = [l.name for l in self.sc.lanes]
        if cache.exists():
            d = np.load(cache)
            if all(n in d for n in names):
                return {n: d[n] for n in names}
        t0 = time.time()
        sg, pxy = self.sc.s_grid, self.sc.path_xy
        pz = np.interp(sg, self.path_s, self.path[:, 2])
        vis = {}
        for lane in self.sc.lanes:
            tab = np.zeros((len(sg), lane.n), dtype=bool)
            for i in range(len(sg)):
                d = np.linalg.norm(lane.xy - pxy[i][None, :], axis=1)
                idx = np.nonzero(d <= UGV_RANGE)[0]
                if len(idx):
                    tab[i, idx] = self.cells_visible((pxy[i, 0], pxy[i, 1], pz[i] + EGO_SENSOR_H), lane, idx, near=0.3)
            vis[lane.name] = tab
        cache.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(cache, **vis)
        print(f"[{self.variant}] ego visibility table built in {time.time() - t0:.1f} s -> {cache.name}", flush=True)
        return vis

    def actor_visible(self, src_xyz, actor, near: float, cone=None) -> bool:
        """True if any of a few body points of `actor` is in line of sight (and, for the UAV, in the camera cone)."""
        L = self.carla.Location
        tf = actor.get_transform()
        bb = actor.bounding_box
        yaw = math.radians(tf.rotation.yaw)
        c, s = math.cos(yaw), math.sin(yaw)
        ex, ey, ez = bb.extent.x, bb.extent.y, bb.extent.z
        bc = bb.location
        pts = [(0.0, 0.0, 0.0), (0.0, 0.0, 0.8 * ez), (0.7 * ex, 0.0, 0.0), (-0.7 * ex, 0.0, 0.0)]
        src = L(*map(float, src_xyz))

        def inside(p):
            dx, dy, dz = p.x - tf.location.x, p.y - tf.location.y, p.z - tf.location.z
            lx, ly = c * dx + s * dy, -s * dx + c * dy
            return (abs(lx - bc.x) <= ex + 0.3) and (abs(ly - bc.y) <= ey + 0.3) and (abs(dz - bc.z) <= ez + 0.3)

        for px, py, pz in pts:
            wx = tf.location.x + c * (bc.x + px) - s * (bc.y + py)
            wy = tf.location.y + s * (bc.x + px) + c * (bc.y + py)
            wz = tf.location.z + bc.z + pz
            if cone is not None and not cone(wx, wy, wz):
                continue
            if cone is None and math.dist(src_xyz, (wx, wy, wz)) > UGV_RANGE:
                continue
            if self.ray_ok(src, L(wx, wy, wz), near, inside):
                return True
        return False

    # ---------------- ego
    def _spawn_ego(self):
        carla = self.carla
        i0 = 0
        p, q = self.path[i0], self.path[i0 + 3]
        yaw = math.degrees(math.atan2(q[1] - p[1], q[0] - p[0]))
        ego = self.world.spawn_actor(self.bp.find(EGO_BP), carla.Transform(carla.Location(p[0], p[1], p[2] + 0.3),
                                                                           carla.Rotation(yaw=yaw)))
        self.max_steer = math.radians(max(w.max_steer_angle for w in ego.get_physics_control().wheels))
        for _ in range(10):
            ego.apply_control(carla.VehicleControl(brake=1.0, manual_gear_shift=True, gear=1))
            self.world.tick()
        return ego

    def _project(self, xy, s_prev: float) -> tuple[float, float, float]:
        """Arc length s (window search around s_prev), signed lateral error, path heading at s."""
        lo = np.searchsorted(self.path_s, s_prev - 6.0)
        hi = np.searchsorted(self.path_s, s_prev + 12.0)
        lo, hi = max(lo, 0), min(max(hi, lo + 2), len(self.path_s))
        seg = self.path[lo:hi, :2]
        best = (np.inf, s_prev, 0.0, 0.0)
        for k in range(len(seg) - 1):
            a, b = seg[k], seg[k + 1]
            e = b - a
            L2 = float(e @ e)
            t = float(np.clip(np.dot(xy - a, e) / max(L2, 1e-12), 0.0, 1.0))
            pnt = a + t * e
            d = float(np.linalg.norm(xy - pnt))
            if d < best[0]:
                s = self.path_s[lo + k] + t * (self.path_s[lo + k + 1] - self.path_s[lo + k])
                cross = e[0] * (xy[1] - a[1]) - e[1] * (xy[0] - a[0])
                best = (d, s, math.copysign(d, cross), math.atan2(e[1], e[0]))
        return best[1], best[2], best[3]

    def _steer(self, xy, yaw, s, v) -> float:
        Ld = max(4.0, 0.9 * v)
        k = min(int(np.searchsorted(self.path_s, s + Ld)), len(self.path_s) - 1)
        tx, ty = self.path[k, 0] - xy[0], self.path[k, 1] - xy[1]
        alpha = math.atan2(ty, tx) - yaw
        alpha = (alpha + math.pi) % (2 * math.pi) - math.pi
        wheelbase = 2.7          # Prius
        delta = math.atan2(2.0 * wheelbase * math.sin(alpha), max(math.hypot(tx, ty), 1e-3))
        return float(np.clip(delta / self.max_steer, -1.0, 1.0))

    # ---------------- one episode
    def run(self, method: str, ctrl: str, seed: int, episode, trace: bool = False, r_uav_plan: float = C.R_UAV,
            uav_fov_deg: float = UAV_FOV_DEG, uav_alt: float = UAV_ALT, log_every: int = 1) -> dict:
        carla = self.carla
        L = carla.Location
        spec = C.POLICIES[method]
        sense = "ego" if spec is None else ("full" if spec == "full" else "uav")
        pol = spec if isinstance(spec, dict) else None
        if pol is not None and r_uav_plan != C.R_UAV:
            pol = dict(pol)
            if "opt" in pol:
                pol["opt"] = dict(pol["opt"], r_uav=r_uav_plan)
            else:
                pol["r_uav"] = r_uav_plan
        uav_on, full = sense == "uav", sense == "full"
        tan_half = math.tan(math.radians(uav_fov_deg / 2.0))
        sc = self.sc
        lanes = {l.name: l for l in sc.lanes}
        rng = np.random.default_rng(20_000 + seed)
        actors = []
        ego = None
        rows, trace_steps = [], []
        try:
            self._park_drone()
            dbg("spawn ego")
            ego = self._spawn_ego()
            actors.append(ego)
            dbg("ego ok")
            ext = ego.bounding_box.extent
            front = float(ego.bounding_box.location.x + ext.x)      # centre -> front bumper along the heading
            # hidden road users (spawned below ground, placed when on the map)
            agents = [C.Agent(a.lane, a.speed, a.d0, route=a.route) for a in episode.agents]
            ag_actors = []
            for ag in agents:
                kind = lanes[ag.lane].kind
                bp = self.bp.find(WALKER_BP if kind == "ped" else CAR_BP)
                if bp.has_attribute("is_invincible"):
                    bp.set_attribute("is_invincible", "false")
                a = self.world.spawn_actor(bp, carla.Transform(L(0.0, 0.0, -80.0 - 5 * len(ag_actors))))
                a.set_simulate_physics(False)
                ag_actors.append(a)
                actors.append(a)
                dbg("spawned agent", ag.lane, ag.route, a.type_id)
            self.world.tick()
            dbg("agents ok, run-up")
            # -------- run-up to the measurement origin (not timed, no traffic, no sensing)
            s_meas, v_tgt, pedal_int, a_prev = float(self.path_s[0]) + front, 0.0, 0.0, 0.0
            for i_ru in range(int(40.0 / DT_SIM)):
                tf = ego.get_transform()
                vel = ego.get_velocity()
                v = math.hypot(vel.x, vel.y)
                xy = np.array([tf.location.x, tf.location.y])
                s_c, lat, _ = self._project(xy, s_meas - front)
                s_meas = s_c + front
                if i_ru % 40 == 0:
                    dbg("run-up", i_ru, "xy", xy.round(1), "s", round(s_meas, 1), "v", round(v, 2))
                if s_meas >= 0.0:
                    break
                a_cmd = float(np.clip((min(C.V_NOM, float(sc.path_cap(np.array([max(s_meas, 0.0)]))[0])) - v) / 0.5,
                                      -C.A_COMF, C.A_ACC))
                v_tgt, pedal_int, ctrl_out = self._pedal(a_cmd, v, v_tgt, pedal_int)
                ctrl_out.steer = self._steer(xy, math.radians(tf.rotation.yaw), s_c, v)
                ego.apply_control(ctrl_out)
                self.world.tick()
            else:
                raise RuntimeError("run-up did not reach s = 0")
            # place the hidden road users at t = 0 and let one step pass so the world matches t = 0
            dbg("run-up done s", s_meas)
            self._place_agents(agents, ag_actors, 0.0)
            ego.apply_control(ctrl_out)
            self.world.tick()
            dbg("t0 placed")
            # -------- episode
            T = {st.name: np.zeros(st.n) for st in sc.lanes}
            T_hid = {st.name: np.zeros(st.n) for st in sc.lanes}
            est = C.EgoState(s=s_meas, v=v, a=0.0)
            uav = np.asarray(episode.uav0, dtype=float).copy()
            uav_v = np.zeros(2)
            target, warm = uav.copy(), sc.centre.copy()
            z0 = float(np.interp(0.0, self.path_s, self.path[:, 2]))
            uav_z = z0 + uav_alt
            uav_dist, plan_ms, exposure = 0.0, [], 0.0
            cross_t = float("nan")
            collided_with = set()
            min_gap = {i: np.inf for i in range(len(agents))}
            margin_at_commit = {st.name: float("nan") for st in sc.lanes}
            seen_last = {st.name: np.zeros(st.n, dtype=bool) for st in sc.lanes}
            a_cmd = 0.0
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
                s_prev = est.s
                s_c, lat, path_yaw = self._project(xy, est.s - front)
                est.s, est.v = s_c + front, v
                # ---- sensing / world model / UAV planning (2 Hz)
                if k % SENSE_EVERY == 0:
                    dbg("sense k", k, "t", t, "s", round(est.s, 2), "v", round(v, 2))
                    src = (tf.location.x, tf.location.y, tf.location.z + EGO_SENSOR_H)
                    cam_xyz = (uav[0], uav[1], uav_z)

                    def cone(wx, wy, wz):
                        return math.hypot(wx - uav[0], wy - uav[1]) <= (uav_z - wz) * tan_half

                    for st in sc.lanes:
                        n = st.name
                        if full:
                            seen = np.ones(st.n, dtype=bool)
                        else:
                            seen = np.zeros(st.n, dtype=bool)
                            d = np.linalg.norm(st.xy - xy[None, :], axis=1)
                            idx = np.nonzero(d <= UGV_RANGE)[0]
                            if len(idx):
                                seen[idx] = self.cells_visible(src, st, idx, near=NEAR_EGO)
                            if uav_on:
                                hz = (uav_z - (self.cellz[n] + TARGET_H)) * tan_half
                                du = np.linalg.norm(st.xy - uav[None, :], axis=1)
                                idx = np.nonzero(du <= hz)[0]
                                if len(idx):
                                    seen[idx] |= self.cells_visible(cam_xyz, st, idx, near=1.0)
                        seen_last[n] = seen
                        occ = np.zeros(st.n, dtype=bool)
                        w = 2 if st.kind == "car" else 1
                        for i_ag, ag in enumerate(agents):
                            if ag.lane != n:
                                continue
                            c_idx = st.cell(ag.d(t), ag.route)
                            if c_idx is None:
                                continue
                            if np.isnan(ag.detected_at) and not full:
                                act = ag_actors[i_ag]
                                if self.actor_visible(src, act, NEAR_EGO) or (
                                        uav_on and self.actor_visible(cam_xyz, act, 1.0, cone=cone)):
                                    ag.detected_at = t
                            ch = st.chain_of(c_idx)
                            occ[max(c_idx - w, ch.start):min(c_idx + w + 1, ch.stop)] = True
                        seed_arr = np.where(seen, C.INF, np.maximum(T[n], t))
                        seed_arr[occ] = t
                        T[n] = st.propagate(seed_arr[None, :], t)[0]
                        T_hid[n] = st.propagate(np.where(seen, C.INF, np.maximum(T_hid[n], t))[None, :], t)[0]
                    dbg("sensed")
                    if uav_on:
                        target, ms = C.plan_uav(sc, pol, T, t, est, uav, warm, rng, ctrl)
                        if pol["kind"] in ("tv", "ig"):
                            warm = target
                        plan_ms.append(ms)
                    if trace:
                        img = getattr(self, "uav_last", None)
                        hook = getattr(self, "_trace_hook", None)
                        trace_steps.append(dict(uav_img=None if img is None else _img_np(img), t=t,
                                                extra=hook(t, src, cam_xyz) if hook else None, uav=uav.copy(), target=np.asarray(target).copy(), ego_s=est.s,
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
                Tb = {n: a[None, :] for n, a in T.items()}
                for st in sc.lanes:
                    s_commit, s_out = st.s_cp - C.CP_HALF - 0.5, st.s_cp + C.CP_HALF + 4.0
                    tph = float(C.t_phantom(st, Tb[st.name], t)[0])
                    if s_prev <= s_commit < est.s:
                        margin_at_commit[st.name] = tph - float(C.t_travel(s_out - est.s, est.v))
                    if s_commit < est.s < s_out and \
                            float(C.t_travel(s_out - est.s, est.v)) > float(C.t_phantom(st, T_hid[st.name][None, :], t)[0]):
                        exposure += DT_SIM
                        break
                if est.s >= sc.s_exit and np.isnan(cross_t):
                    cross_t = t
                if trace and getattr(self, "_tick_hook", None):
                    self._tick_hook(t, k, (tf.location.x, tf.location.y, tf.location.z, yaw), (uav[0], uav[1], uav_z),
                                    [(ag.lane, ag.route, ag.d(t), ag.detected_at) for ag in agents])
                if k % log_every == 0:
                    rows.append(dict(t=t, s=est.s, v=v, a_meas=acc.x * math.cos(yaw) + acc.y * math.sin(yaw),
                                     a_cmd=a_cmd, v_tgt=v_tgt, thr=ctrl_out.throttle if k else 0.0,
                                     brk=ctrl_out.brake if k else 0.0, x=xy[0], y=xy[1], yaw=yaw, lat_err=lat, uav_x=uav[0], uav_y=uav[1],
                                     tgt_x=float(target[0]), tgt_y=float(target[1]), yielding=int(est.yielding)))
                if not np.isnan(cross_t) or k == n_steps:
                    break
                # ---- ego decision (10 Hz) and actuation (20 Hz)
                if k % CTRL_EVERY == 0:
                    v_ref = float(C.vref_batch(sc, Tb, np.array([est.s]), np.array([est.v]), ctrl, t)[0])
                    # jerk limit acts on the realised acceleration: a car at rest has a = 0 (S6's ideal ego
                    # resets it at the hold point; the physical ego stops a few dm short of it)
                    est.a = a_prev if v > 0.5 else max(a_prev, 0.0)
                    a_cmd = C.ego_accel(sc, est, v_ref, agents, t)
                    a_prev = a_cmd
                v_tgt, pedal_int, ctrl_out = self._pedal(a_cmd, v, v_tgt, pedal_int)
                ctrl_out.steer = self._steer(xy, yaw, est.s - front, v)
                ego.apply_control(ctrl_out)
                # ---- UAV kinematics (speed and acceleration limited) towards the target
                if uav_on:
                    d_vec = np.asarray(target) - uav
                    dist = float(np.linalg.norm(d_vec))
                    v_des = (d_vec / max(dist, 1e-9)) * min(C.V_UAV, math.sqrt(2.0 * UAV_ACC * dist)) if dist > 1e-3 else np.zeros(2)
                    dv = v_des - uav_v
                    dvn = float(np.linalg.norm(dv))
                    if dvn > UAV_ACC * DT_SIM:
                        dv *= UAV_ACC * DT_SIM / dvn
                    uav_v = uav_v + dv
                    step = uav_v * DT_SIM
                    uav = uav + step
                    uav_dist += float(np.linalg.norm(step))
                    self._set_drone(uav[0], uav[1], uav_z)          # constant heading: the gimbal camera is nadir
                    if trace:
                        cam.set_transform(carla.Transform(L(float(uav[0]), float(uav[1]), float(uav_z - 0.5)),
                                                          carla.Rotation(pitch=-90.0, yaw=-90.0)))   # image up = -y
                self._place_agents(agents, ag_actors, t + DT_SIM)
                self.world.tick()
            # -------- metrics
            log = rows
            tt = np.array([r["t"] for r in log])
            vv = np.array([r["v"] for r in log])
            acmd = np.array([r["a_cmd"] for r in log])
            a_raw = np.gradient(vv, tt) if len(tt) > 2 else np.zeros_like(vv)
            w = max(1, int(round(0.5 / DT_SIM / log_every)))
            a_f = np.convolve(a_raw, np.ones(w) / w, mode="same")
            jerk = np.gradient(a_f, tt) if len(tt) > 2 else np.zeros_like(vv)
            mask = tt <= (cross_t if not np.isnan(cross_t) else T_END)
            # moving-phase peak deceleration: 0.2 s central difference, samples with v >= 1 m/s (excludes the
            # tyre model's snap to rest in the last instant of a stop, common to all methods)
            h = max(1, int(round(0.1 / DT_SIM / log_every)))
            a_c = np.full_like(vv, np.nan)
            if len(vv) > 2 * h:
                a_c[h:-h] = (vv[2 * h:] - vv[:-2 * h]) / (tt[2 * h:] - tt[:-2 * h])
            mov = mask & (vv >= 1.0) & np.isfinite(a_c)
            row = dict(variant=self.variant, method=method, ctrl=ctrl, seed=seed, config=episode.config,
                       cross_time_s=cross_t if not np.isnan(cross_t) else T_END, completed=int(not np.isnan(cross_t)),
                       exposure_s=exposure, collision=int(len(collided_with) > 0),
                       min_gap_m=float(min(min_gap.values())) if min_gap else float("nan"),
                       max_decel_cmd=float(max(0.0, -acmd[mask].min())),
                       max_decel_raw=float(max(0.0, -a_raw[mask].min())),
                       max_decel_f05=float(max(0.0, -a_f[mask].min())),
                       max_decel_mov=float(max(0.0, -a_c[mov].min())) if mov.any() else 0.0,
                       jerk_rms=float(np.sqrt(np.mean(jerk[mask] ** 2))),
                       emergency=int(acmd[mask].min() < -C.A_COMF - 1e-6),
                       uav_dist_m=uav_dist,
                       plan_ms_med=float(np.median(plan_ms)) if plan_ms else 0.0,
                       plan_ms_p95=float(np.percentile(plan_ms, 95)) if plan_ms else 0.0,
                       lat_err_rms=float(np.sqrt(np.mean(np.array([r["lat_err"] for r in log]) ** 2))),
                       stopped_s=float((vv[mask] < 0.3).sum() * DT_SIM * log_every))
            for n, mval in margin_at_commit.items():
                row[f"margin_{n}"] = mval
            for i_ag, ag in enumerate(agents):
                row.setdefault("agents", []).append(dict(lane=ag.lane, route=ag.route, speed=ag.speed, d0=ag.d0,
                                                         arrival=ag.d0 / ag.speed, detected=ag.detected_at,
                                                         min_gap=min_gap[i_ag], collided=int(i_ag in collided_with)))
            row["agents"] = json.dumps(row.get("agents", []))
            row["_log"] = log
            if trace:
                row["_trace"] = trace_steps
            return row
        finally:
            for a in actors:                      # stop streaming sensors first (destroying a listening camera can hang)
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

    def _pedal(self, a_cmd: float, v: float, v_tgt: float, pedal_int: float):
        """Feed-forward from the calibrated actuator map plus PI on an integrated target speed."""
        v_tgt = float(np.clip(v_tgt + a_cmd * DT_SIM, 0.0, C.V_NOM + 1.0))
        v_tgt = float(np.clip(v_tgt, v - 1.5, v + 1.5))
        err = v_tgt - v
        pedal_int = float(np.clip(pedal_int + KI_V * err * DT_SIM, -0.3, 0.3))
        a_need = a_cmd + K_DRAG * v
        ff = a_need / K_THR if a_need >= 0.0 else a_need / K_BRK
        u = ff + KP_V * err + pedal_int
        carla = self.carla
        if v < 0.3 and a_cmd <= 0.0:
            return v_tgt, 0.0, carla.VehicleControl(throttle=0.0, brake=0.6, manual_gear_shift=True, gear=1)
        if u >= 0.0:
            return v_tgt, pedal_int, carla.VehicleControl(throttle=float(min(u, 1.0)), brake=0.0, manual_gear_shift=True, gear=1)
        return v_tgt, pedal_int, carla.VehicleControl(throttle=0.0, brake=float(min(-u, 1.0)), manual_gear_shift=True, gear=1)

    def _place_agents(self, agents, ag_actors, t: float):
        carla = self.carla
        for ag, act in zip(agents, ag_actors):
            g = self.geo[ag.lane]
            p = g.place(ag.d(t), ag.route)
            if p is None:
                act.set_transform(carla.Transform(carla.Location(0.0, 0.0, -80.0)))
                continue
            x, y, z, yy = p
            zz = z + (0.95 if g.kind == "ped" else 0.02)
            act.set_transform(carla.Transform(carla.Location(float(x), float(y), float(zz)),
                                              carla.Rotation(yaw=math.degrees(yy))))

    def _spawn_uav_camera(self, uav, uav_z, fov):
        carla = self.carla
        bp = self.bp.find("sensor.camera.rgb")
        bp.set_attribute("image_size_x", "800")
        bp.set_attribute("image_size_y", "800")
        bp.set_attribute("fov", f"{fov:.1f}")
        cam = self.world.spawn_actor(bp, carla.Transform(carla.Location(float(uav[0]), float(uav[1]), float(uav_z - 0.5)),
                                                         carla.Rotation(pitch=-90.0, yaw=-90.0)))
        self.uav_last = None
        cam.listen(lambda img: setattr(self, "uav_last", img))
        return cam

    def close(self):
        for _, a in self.occluders:
            try:
                a.destroy()
            except Exception:
                pass
        self.world.apply_settings(self.original_settings)
