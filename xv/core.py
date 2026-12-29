"""X-VAO core for the CARLA-Air study (pure numpy; shared by the 2-D reference and the CARLA runner).

Relative to ``xr.core`` (the first version of the lane-graph core) this module

* makes the clearance certificate sound: the time the ego needs to clear a conflict zone is taken from
  its own max-progress speed profile under the path speed cap (``Route.clear``), not from a straight-line
  acceleration to 8 m/s (which ignored the 5.5 m/s turn cap and made the oracle brake hard / pass close);
* uses ONE safety margin for phantoms and for tracked road users, and latches a commitment at the point
  of no return, so a granted certificate is never revoked by the reactive layer;
* separates the two reasons to hold: a *tracked* road user (stop at the stop line) and *phantom* mass
  only (creep-and-peek at 1 m/s, counted as exposure);
* supports several candidate ego maneuvers (routes) with a prior: the intent of the paper;
* adds further baselines (static vantage point, escort, scene-wide information
  gain) and the overlap surrogate of Eq. (16) on the lane graph.

Notation (paper):  T_t(c) earliest time a not-yet-observed road user can be at lane cell c (set-based
phantom prediction); phantom-free horizon of zone z: phi_z = min_{c in CZ} T(c) - t; clearance time
tau_z(s, v); certificate: tau_z + MARGIN <= phi_z.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field

import numpy as np

from xr.core import Net, curvature_cap  # noqa: F401  (same lane-graph object and curvature cap as xr.core)

# ---------------- constants ----------------
CP_HALF = 2.5
D_MAX = 120
TICK = 0.5                     # sensing / UAV replanning period [s]
DT = 0.1                       # ego decision step [s]
V_NOM = 8.0
A_COMF, A_ACC, A_EMERG, J_MAX = 2.0, 1.5, 8.0, 3.0
A_PLAN = 0.7 * A_COMF          # deceleration of the planned stop (leaves headroom to A_COMF)
V_CRAWL = 1.0                  # creep-and-peek speed
MARGIN = 0.5                   # safety margin [s] of every certificate (phantoms and tracked road users)
STOP_BACK = {"car": 2.0, "ped": 0.5}   # stop line for a tracked road user: this far before its zone
R_UAV = 22.0                   # planner's footprint radius
V_UAV = 15.0
CEM_M, CEM_ITERS, CEM_ELITE = 64, 3, 8
LAMBDA_EXP = 600.0
H_STEPS = 16
ASSUMED_V = {"car": 9.0, "ped": 1.3}
EGO_LEN, EGO_HW = 4.5, 0.95             # ego body (front bumper at s)
AGENT_HW = {"car": 1.0, "ped": 0.4}     # half width of a road user of the stream ...
AGENT_HL = {"car": 2.5, "ped": 0.4}     # ... and half length
BUF = 0.5                               # geometric buffer around the conflict area [m]
D_CHAIN = 8.0                           # zones closer than a braking distance are certified jointly [m]
UAV_ACC = 5.0                           # UAV acceleration limit (planner and both simulators)
W_SLACK = 0.0                           # weight of the certificate slack in the rollout value [m / s]
SLACK_CAP = 2.0                         # ... saturating at this slack [s]
W_FLY = 0.05                            # flight-distance regulariser of the UAV objective [value / m]
STALE_S = 4.0                  # scene-IG: a cell not seen for this long counts as unknown again
EGO_NEAR = 15.0                # scene-IG: radius the ego is assumed to see around itself
SIGMA_BETA = 15.0              # overlap surrogate: sensitivity length [m]
INF = np.inf
DV = 0.25


def rollout(start: np.ndarray, targets: np.ndarray, h: int, v_uav: float = V_UAV) -> np.ndarray:
    """Planner's UAV model: straight line to the target with a trapezoidal speed profile (UAV_ACC, v_uav),
    then hover. (M, h+1, 2)."""
    delta = targets - start[None, :]
    dist = np.linalg.norm(delta, axis=1)
    unit = np.where(dist[:, None] > 1e-9, delta / np.maximum(dist[:, None], 1e-9), 0.0)
    t = TICK * np.arange(h + 1)[None, :]
    D = dist[:, None]
    vp = np.minimum(v_uav, np.sqrt(UAV_ACC * D))                     # peak speed (triangular profile if short)
    ta = vp / UAV_ACC
    tc = np.maximum(D / np.maximum(vp, 1e-9) - ta, 0.0)              # cruise time
    acc = 0.5 * UAV_ACC * np.minimum(t, ta) ** 2
    cru = vp * np.clip(t - ta, 0.0, tc)
    td = np.clip(t - ta - tc, 0.0, ta)
    dec = vp * td - 0.5 * UAV_ACC * td ** 2
    travelled = np.minimum(acc + cru + dec, D)
    return start[None, None, :] + travelled[:, :, None] * unit[:, None, :]


def conflict_geometry(st: Net, s_grid: np.ndarray, path_xy: np.ndarray) -> tuple[float, float, float, float]:
    """Conflict area of stream st with the ego path from the swept ego body (handles oblique crossings).

    Returns (a, b, ext_up, ext_dn): the front-bumper interval [a, b] in which the ego body overlaps the
    stream corridor (stream centreline +/- road-user half width + BUF), and how far upstream / downstream
    of the conflict point a road user's centre can be while its body overlaps the swept ego body."""
    hw = AGENT_HW[st.kind] + BUF
    c = st.cells_[:26, :2]
    dirn = (c[0] - c[1]) / max(np.linalg.norm(c[0] - c[1]), 1e-9)          # direction of travel at the CP
    dd = np.arange(-15.0, 25.0 + 1e-9, 0.25)
    cl = np.where(dd[:, None] >= 0.0,
                  np.stack([np.interp(np.maximum(dd, 0.0), np.arange(26.0), c[:, 0]),
                            np.interp(np.maximum(dd, 0.0), np.arange(26.0), c[:, 1])], axis=1),
                  c[0][None, :] - dd[:, None] * dirn[None, :])                # dd < 0: downstream extrapolation
    head = np.unwrap(np.arctan2(np.gradient(path_xy[:, 1]), np.gradient(path_xy[:, 0])))
    back = np.arange(0.0, EGO_LEN + 1e-9, 0.5)
    a = b = None
    d_lo, d_hi = INF, -INF
    for i, s in enumerate(s_grid):
        if abs(s - st.s_cp) > 25.0:
            continue
        sb = s - back
        px, py = np.interp(sb, s_grid, path_xy[:, 0]), np.interp(sb, s_grid, path_xy[:, 1])
        hh = np.interp(sb, s_grid, head)
        pts = np.concatenate([np.stack([px - o * np.sin(hh), py + o * np.cos(hh)], axis=1) for o in (-EGO_HW, 0.0, EGO_HW)])
        dist = np.linalg.norm(pts[:, None, :] - cl[None, :, :], axis=2)
        j = dist.argmin(axis=1)
        inside = dist[np.arange(len(pts)), j] <= hw
        if inside.any():
            a = s if a is None else a
            b = s
            d_lo, d_hi = min(d_lo, float(dd[j[inside]].min())), max(d_hi, float(dd[j[inside]].max()))
    assert a is not None, f"{st.name}: the ego path does not cross the stream corridor"
    hl = AGENT_HL[st.kind] + BUF
    return float(a - BUF), float(b + BUF), float(d_hi + hl), float(-d_lo + hl)


# ---------------- route = one candidate ego maneuver ----------------

@dataclass
class Route:
    name: str
    lanes: list                             # conflict streams (Net) of this maneuver
    s_grid: np.ndarray                      # 0.5 m
    path_xy: np.ndarray
    cap: np.ndarray                         # path speed cap on s_grid
    s_exit: float
    centre: np.ndarray
    vis: dict = field(default_factory=dict)        # net name -> (len(s_grid), n) bool: the ego's own view
    cap_fn: object = None

    def __post_init__(self):
        self.order = sorted(self.lanes, key=lambda l: l.s_cp)
        self.zone = {}
        for st in self.lanes:
            a, b, st.ext_up, st.ext_dn = conflict_geometry(st, self.s_grid, self.path_xy)
            st.n_cz = int(np.ceil(st.ext_up)) + 1                  # lane cells inside the conflict area
            self.zone[st.name] = (a, b)
        self.later = {}
        for i, st in enumerate(self.order):
            chain, end = [], self.zone[st.name][1]
            for nx in self.order[i + 1:]:
                z0, z1 = self.zone[nx.name]
                if z0 - STOP_BACK[nx.kind] >= end + D_CHAIN:    # room to brake for nx after clearing the chain
                    break
                chain.append(nx.name)
                end = max(end, z1)
            self.later[st.name] = chain
        self._clear_table()

    def _clear_table(self):
        """tc[i, j, k]: time of the max-progress profile (accel A_ACC, speed <= cap) from (s_i, v_j) to s_{i+k}."""
        n, ds = len(self.s_grid), float(self.s_grid[1] - self.s_grid[0])
        cap = self.path_cap(self.s_grid)
        self.vg = np.arange(0.0, V_NOM + 1e-9, DV)
        tc = np.zeros((n, len(self.vg), n), dtype=np.float32)
        v = np.repeat(self.vg[None, :], n, axis=0)
        t = np.zeros_like(v)
        idx = np.arange(n)
        for k in range(1, n):
            nxt = np.minimum(idx + k, n - 1)
            vn = np.sqrt(np.minimum(cap[nxt][:, None] ** 2, v ** 2 + 2.0 * A_ACC * ds))
            t = t + 2.0 * ds / np.maximum(v + vn, 1e-6)
            tc[:, :, k] = t
            v = vn
        self.tc = tc
        self._ds = ds

    def clear(self, s, v, s_to: float) -> np.ndarray:
        """Clearance time: earliest time the front bumper can reach s_to from (s, v). Conservative rounding."""
        s = np.atleast_1d(np.asarray(s, dtype=float))
        v = np.atleast_1d(np.asarray(v, dtype=float))
        n = len(self.s_grid)
        i = np.clip(np.floor((s - self.s_grid[0]) / self._ds).astype(int), 0, n - 1)
        j = np.clip(np.floor(v / DV + 1e-9).astype(int), 0, len(self.vg) - 1)
        k = np.ceil((s_to - self.s_grid[i]) / self._ds - 1e-9).astype(int)
        out = self.tc[i, j, np.clip(k, 0, n - 1)].astype(float)
        return np.where(k <= 0, 0.0, out)

    def idx(self, s):
        return np.clip(np.round((np.asarray(s) - self.s_grid[0]) / 0.5).astype(int), 0, len(self.s_grid) - 1)

    def path_cap(self, s) -> np.ndarray:
        if self.cap_fn is not None:
            return self.cap_fn(np.asarray(s, dtype=float))
        return np.interp(np.asarray(s, dtype=float), self.s_grid, self.cap)

    def ego_xy(self, s) -> np.ndarray:
        s = np.atleast_1d(np.asarray(s, dtype=float))
        return np.stack([np.interp(s, self.s_grid, self.path_xy[:, 0]),
                         np.interp(s, self.s_grid, self.path_xy[:, 1])], axis=-1)

    def hold(self, st: Net, s: np.ndarray) -> np.ndarray:
        """Hold line of st; moved back before an earlier zone if it would lie inside it (cannot wait there)."""
        a = self.zone[st.name][0]
        out = np.full(len(s), a)
        for other in self.order:
            if other.s_cp >= st.s_cp:
                break
            z0, z1 = self.zone[other.name]
            out = np.where((z0 < out) & (out <= z1) & (s <= z0), z0, out)
        return out


@dataclass
class World:
    variant: str
    routes: dict                            # name -> Route
    centre: np.ndarray
    s_fork: float = 43.0                    # the candidate maneuvers share the approach up to here
    scene_xy: np.ndarray | None = None      # (K, 2) road/sidewalk cells of the whole scene (scene-wide IG)
    side_traffic: bool = False

    def __post_init__(self):
        self.nets = {}
        for rt in self.routes.values():
            for st in rt.lanes:
                assert st.name not in self.nets, f"net names must be unique across routes: {st.name}"
                self.nets[st.name] = st
        self.route_of = {st.name: rn for rn, rt in self.routes.items() for st in rt.lanes}


# ---------------- ground policy ----------------

def t_phantom(st: Net, T: np.ndarray, t: float) -> np.ndarray:
    """Phantom-free horizon: time until a not-yet-observed road user can enter the conflict area."""
    return np.maximum(0.0, T[:, :st.n_cz].min(axis=1) - t)


@dataclass
class EgoState:
    s: float = 0.0
    v: float = V_NOM
    a: float = 0.0
    route: str = "left"
    comm: dict = field(default_factory=dict)       # zone name -> committed
    emergency: bool = False
    hard: bool = False


@dataclass
class Agent:
    lane: str
    speed: float
    d0: float
    route: int = -1
    detected_at: float = float("nan")

    def d(self, t: float) -> float:
        return self.d0 - self.speed * t


def tracks_of(world: World, agents: list, t: float) -> dict:
    """Zone-occupancy windows (absolute times) of the detected road users (constant-velocity tracks)."""
    out = {}
    for ag in agents:
        if np.isnan(ag.detected_at):
            continue
        st = world.nets[ag.lane]
        d = ag.d(t)
        if d < -st.ext_dn:
            continue
        out.setdefault(ag.lane, []).append((t + (d - st.ext_up) / ag.speed, t + (d + st.ext_dn) / ag.speed))
    return out


def vref(rt: Route, Tb: dict, tracks: dict, s, v, t: float, comm: dict, t_ph: float | None = None):
    """Speed reference of the certificate law for a batch of ego states.

    Returns (v_ref, hard, d_stop): hard marks states held by a tracked road user (stop, do not creep),
    d_stop the distance to its stop line. ``comm`` (zone -> bool array) is the commitment latch, updated
    in place. ``t_ph`` is the clock of the phantom horizon (differs from t only in the no-ageing ablation).
    """
    t_ph = t if t_ph is None else t_ph
    m = len(s)
    cap = rt.path_cap(s)
    out = cap.copy()
    hard = np.zeros(m, dtype=bool)
    d_stop = np.full(m, INF)
    ph_ok, det = {}, {}
    for st in rt.lanes:
        n = st.name
        a, b = rt.zone[n]
        need_out, need_in = rt.clear(s, v, b), rt.clear(s, v, a)
        ph_ok[n] = need_out + MARGIN <= t_phantom(st, Tb[n], t_ph)
        d = np.zeros(m, dtype=bool)
        for t_in, t_out in tracks.get(n, ()):
            d |= (t + need_out + MARGIN > t_in) & (t + need_in < t_out + MARGIN)
        det[n] = d
    d_pnr = v ** 2 / (2.0 * A_PLAN)
    for st in rt.order:
        n = st.name
        a, b = rt.zone[n]
        ok, dd = ph_ok[n] & ~det[n], det[n].copy()
        for nx in rt.later[n]:
            ok = ok & ph_ok[nx] & ~det[nx]
            dd = dd | det[nx]
        hold = rt.hold(st, s)
        newc = ok & (s >= hold - d_pnr - 1.0) & (s < b)        # past the point of no return with a certificate
        comm[n] = comm[n] | newc
        for nx in rt.later[n]:
            comm[nx] = comm[nx] | newc
        blocked = (s < b) & ~comm[n] & ~ok & ~(s > st.s_cp - 1.0)     # deep inside: clear the zone
        hline = np.where(dd, hold - STOP_BACK[st.kind], hold)
        v_hold = np.sqrt(2.0 * A_PLAN * np.maximum(0.0, hline - s))
        lim = np.where(dd, v_hold, np.maximum(V_CRAWL, v_hold))
        out = np.where(blocked, np.minimum(out, lim), out)
        hd = blocked & dd
        d_stop = np.where(hd, np.minimum(d_stop, hline - s), d_stop)
        hard |= hd
    return out, hard, d_stop


def exposed(rt: Route, Tb: dict, s, v, t: float) -> np.ndarray:
    """Front bumper inside a conflict zone that a not-yet-observed road user could reach before it is cleared."""
    out = np.zeros(len(s), dtype=bool)
    for st in rt.lanes:
        a, b = rt.zone[st.name]
        out |= (s > a) & (s < b) & (rt.clear(s, v, b) > t_phantom(st, Tb[st.name], t))
    return out


def ego_accel(world: World, ego: EgoState, T: dict, agents: list, t: float, dt: float = DT) -> float:
    """Acceleration command of the ground policy for the current state (one decision step)."""
    rt = world.routes[ego.route]
    for st in rt.lanes:
        ego.comm.setdefault(st.name, False)
    comm = {n: np.array([c]) for n, c in ego.comm.items()}
    Tb = {st.name: T[st.name][None, :] for st in rt.lanes}
    v_ref, hard, d_stop = vref(rt, Tb, tracks_of(world, agents, t), np.array([ego.s]), np.array([ego.v]), t, comm)
    ego.comm = {n: bool(c[0]) for n, c in comm.items()}
    ego.hard = bool(hard[0])
    a_des = float(np.clip((float(v_ref[0]) - ego.v) / dt, -A_COMF, A_ACC))
    a = float(np.clip(a_des, ego.a - J_MAX * dt, ego.a + J_MAX * dt))
    if ego.hard:
        ds = max(float(d_stop[0]), 0.05)
        need = ego.v ** 2 / (2.0 * ds)
        if need > A_COMF:                                   # the planned stop is no longer enough
            a = -min(A_EMERG, need)
            ego.emergency = ego.emergency or ego.v > 1.0
        if ds <= 0.1 and ego.v < 1.0:
            a = -ego.v / dt
    return a


def ego_step(world: World, ego: EgoState, T: dict, agents: list, t: float) -> None:
    """Ideal ego of the 2-D reference."""
    a = ego_accel(world, ego, T, agents, t)
    ego.a = a
    ego.v = max(0.0, ego.v + a * DT)
    ego.s += ego.v * DT


# ---------------- world model ----------------

def update_T(st: Net, T: np.ndarray, seen: np.ndarray, t: float) -> np.ndarray:
    """One sensing step of the phantom field: seen cells are free now, the rest ages, then propagate."""
    return st.propagate(np.where(seen, INF, np.maximum(T, t))[None, :], t)[0]


def blocking(rt: Route, st: Net, T: np.ndarray, s: float, v: float, t: float) -> np.ndarray:
    """Cells of st whose phantom mass can reach the conflict zone before the ego clears it (demand support)."""
    a, b = rt.zone[st.name]
    if s >= b:
        return np.zeros(st.n, dtype=bool)
    need = float(rt.clear(s, v, b)[0]) + MARGIN
    return np.maximum(T, t) + st.tau - st.ext_up / st.vmax < t + need


# ---------------- UAV policies ----------------

def _footprint(pos: np.ndarray, xy: np.ndarray, r_uav: float) -> np.ndarray:
    return np.sum((pos[:, :, None, :] - xy[None, None, :, :]) ** 2, axis=-1) <= r_uav ** 2


def route_probs(world: World, pol: dict, ego: EgoState) -> dict:
    """Maneuver prior the UAV plans with (the paper's P_t^g)."""
    mode = pol.get("intent", "shared")
    names = list(world.routes)
    if len(names) == 1 or mode == "shared":
        return {ego.route: 1.0}
    if mode == "wrong":
        other = [n for n in names if n != ego.route]
        return {other[0]: 1.0}
    if mode == "infer" and ego.s >= world.s_fork + 8.0:        # the turn has become observable
        return {ego.route: 1.0}
    if mode == "prior":
        p = pol.get("p_true", 0.8)
        return {n: (p if n == ego.route else (1.0 - p) / (len(names) - 1)) for n in names}
    return {n: 1.0 / len(names) for n in names}


def tv_value(world: World, probs: dict, T: dict, t: float, ego: EgoState, tracks: dict, start, targets,
             opt: dict) -> np.ndarray:
    """X-VAO by counterfactual rollout: expected reduction of the ego's task cost (progress - lambda * exposure)."""
    h_steps, lam = opt.get("h", H_STEPS), opt.get("lam", LAMBDA_EXP)
    tv, graph = opt.get("tv", True), opt.get("graph", True)
    r_uav, v_uav = opt.get("r_uav", R_UAV), opt.get("v_uav", V_UAV)
    modes = opt.get("modes", ((1.0, V_NOM),))
    w_slack = opt.get("w_slack", W_SLACK)
    m = len(targets) + 1
    pos = rollout(start, targets, h_steps, v_uav)[:, 1:, :]
    value = np.zeros(m)
    for rname, p in probs.items():
        if p <= 0.0:
            continue
        rt = world.routes[rname]
        vis, T0, blind = {}, {}, {}
        for st in rt.lanes:
            w = _footprint(pos, st.xy, r_uav)
            vis[st.name] = np.concatenate([w, np.zeros((1,) + w.shape[1:], dtype=bool)], axis=0)
            b = np.zeros(st.n, dtype=bool)
            b[st.nm:] = not graph
            blind[st.name] = b
            T0[st.name] = np.where(b, INF, T[st.name])
        for pm, vcap in modes:
            Tr = {n: np.repeat(a[None, :], m, axis=0) for n, a in T0.items()}
            s = np.full(m, ego.s)
            v = np.full(m, ego.v)
            comm = {st.name: np.full(m, bool(ego.comm.get(st.name, False)) and rname == ego.route) for st in rt.lanes}
            acc = np.zeros(m)
            for h in range(h_steps):
                th = t + (h + 1) * TICK
                tp = th if tv else t
                i_s = rt.idx(s)
                for st in rt.lanes:
                    n = st.name
                    seen = vis[n][:, h, :] | rt.vis[n][i_s] | blind[n][None, :]
                    Tr[n] = st.propagate(np.where(seen, INF, np.maximum(Tr[n], tp)), tp)
                vr, _, _ = vref(rt, Tr, tracks, s, v, th, comm, t_ph=tp)
                vr = np.minimum(vr, vcap)
                v = np.clip(vr, v - A_COMF * TICK, v + A_ACC * TICK)
                s = s + v * TICK
                acc += s - lam * exposed(rt, Tr, s, v, tp)
                if w_slack > 0.0:        # robustness: prefer certificates with slack over borderline ones
                    slack = np.full(m, SLACK_CAP)
                    for st in rt.lanes:
                        b = rt.zone[st.name][1]
                        sl = t_phantom(st, Tr[st.name], tp) - rt.clear(s, v, b) - MARGIN
                        slack = np.where((s < b) & ~comm[st.name], np.minimum(slack, sl), slack)
                    acc += w_slack * np.clip(slack, -SLACK_CAP, SLACK_CAP)
            value += p * pm * (acc - acc[-1])
    return value[:-1]


def ov_value(world: World, probs: dict, T: dict, t: float, ego: EgoState, tracks: dict, start, targets,
             opt: dict) -> np.ndarray:
    """Overlap surrogate (paper Eq. 16 on the lane graph): sum over first-observed cells of
    beta_z(t+h) * Delta U^phant(c, t+h), with the demand and the sensitivity frozen at the no-UAV nominal.

    Delta U^phant(c, t+h): c is a cell whose phantom mass can reach zone z before the ego clears it
    (``blocking``), normalised per zone.  beta_z(t+h): closed-loop sensitivity, here the indicator that the
    nominal ego is being held back at t+h and zone z's phantom certificate is the reason (``beta="hold"``),
    or the Gaussian of the distance to the hold line of the original submission (``beta="gauss"``), or 1.
    An observation keeps its value for VALID_S (first-order stand-in for the ageing of the certificate).
    """
    h_steps = opt.get("h", H_STEPS)
    r_uav, v_uav = opt.get("r_uav", R_UAV), opt.get("v_uav", V_UAV)
    sigma, mode = opt.get("sigma_beta", SIGMA_BETA), opt.get("beta", "hold")
    k_valid = int(round(opt.get("valid_s", 3.0) / TICK))
    m = len(targets) + 1
    pos = rollout(start, targets, h_steps, v_uav)[:, 1:, :]
    value = np.zeros(m)
    for rname, p in probs.items():
        if p <= 0.0:
            continue
        rt = world.routes[rname]
        Tn = {st.name: T[st.name][None, :].copy() for st in rt.lanes}
        s, v = np.array([ego.s]), np.array([ego.v])
        comm = {st.name: np.array([bool(ego.comm.get(st.name, False)) and rname == ego.route]) for st in rt.lanes}
        demand = {st.name: np.zeros((h_steps, st.n)) for st in rt.lanes}
        for h in range(h_steps):
            th = t + (h + 1) * TICK
            i_s = rt.idx(s)
            for st in rt.lanes:
                Tn[st.name] = st.propagate(np.where(rt.vis[st.name][i_s], INF, np.maximum(Tn[st.name], th)), th)
            vr, _, _ = vref(rt, Tn, tracks, s, v, th, comm)
            held = bool(vr[0] < rt.path_cap(s)[0] - 1e-6)
            for st in rt.lanes:
                a, b = rt.zone[st.name]
                blk = blocking(rt, st, Tn[st.name][0], float(s[0]), float(v[0]), th)
                if mode == "hold":
                    ph_ok = float(rt.clear(s, v, b)[0]) + MARGIN <= float(t_phantom(st, Tn[st.name], th)[0])
                    beta = float(held and not ph_ok)
                elif mode == "gauss":
                    beta = float(np.exp(-max(0.0, a - float(s[0])) ** 2 / (2.0 * sigma ** 2)))
                else:
                    beta = 1.0
                demand[st.name][h] = beta * blk / max(int(blk.sum()), 1)
            v = np.clip(vr, v - A_COMF * TICK, v + A_ACC * TICK)
            s = s + v * TICK
        for st in rt.lanes:
            dem = demand[st.name]
            fut = np.stack([dem[h:h + k_valid + 1].max(axis=0) for h in range(h_steps)])   # value of seeing c at step h
            w = np.concatenate([_footprint(pos, st.xy, r_uav), np.zeros((1, h_steps, st.n), dtype=bool)], axis=0)
            seen = np.zeros((m, st.n), dtype=bool)
            for h in range(h_steps):
                first = w[:, h, :] & ~seen
                value += p * (first * fut[h][None, :]).sum(axis=1)
                seen |= w[:, h, :]
    return value[:-1] - value[-1]


def ig_lane_value(world: World, probs: dict, T: dict, t: float, ego: EgoState, tracks: dict, start, targets,
                  opt: dict) -> np.ndarray:
    """Information gain on the lane graph (X-VAO's world model without the task): number of uncertain cells
    (T(c) <= t) of ALL streams observed over the horizon, each counted once, certificates ageing."""
    h_steps = opt.get("h", H_STEPS)
    r_uav, v_uav = opt.get("r_uav", R_UAV), opt.get("v_uav", V_UAV)
    m = len(targets) + 1
    pos = rollout(start, targets, h_steps, v_uav)[:, 1:, :]
    gain = np.zeros(m)
    for st in world.nets.values():
        w = np.concatenate([_footprint(pos, st.xy, r_uav), np.zeros((1, h_steps, st.n), dtype=bool)], axis=0)
        Tr = np.repeat(T[st.name][None, :], m, axis=0)
        counted = np.zeros((m, st.n), dtype=bool)
        for h in range(h_steps):
            th = t + (h + 1) * TICK
            new = w[:, h, :] & (Tr <= th) & ~counted
            gain += new.sum(axis=1)
            counted |= new
            Tr = st.propagate(np.where(w[:, h, :], INF, np.maximum(Tr, th)), th)
    return gain[:-1] - gain[-1]


def ig_scene_value(world: World, probs: dict, T: dict, t: float, ego: EgoState, tracks: dict, start, targets,
                   opt: dict) -> np.ndarray:
    """Scene-centric information gain (the paper's B4): number of unknown cells of the whole scene (roads and
    sidewalks; unknown = not seen during the last STALE_S) observed over the horizon, each counted once."""
    h_steps = opt.get("h", H_STEPS)
    r_uav, v_uav = opt.get("r_uav", R_UAV), opt.get("v_uav", V_UAV)
    last = opt["_last_seen"]
    m = len(targets) + 1
    pos = rollout(start, targets, h_steps, v_uav)[:, 1:, :]
    xy = world.scene_xy
    gain = np.zeros(m)
    counted = np.zeros((m, len(xy)), dtype=bool)
    for h in range(h_steps):
        th = t + (h + 1) * TICK
        w = np.concatenate([np.sum((pos[:, h, None, :] - xy[None, :, :]) ** 2, axis=-1) <= r_uav ** 2,
                            np.zeros((1, len(xy)), dtype=bool)], axis=0)
        new = w & ((th - last)[None, :] > STALE_S) & ~counted
        gain += new.sum(axis=1)
        counted |= new
    return gain[:-1] - gain[-1]


VALUE_FN = {"tv": tv_value, "ov": ov_value, "ig": ig_lane_value, "igs": ig_scene_value}


_GRID = np.stack(np.meshgrid(np.arange(-60.0, 60.0 + 1e-9, 12.0), np.arange(-60.0, 60.0 + 1e-9, 12.0)), -1).reshape(-1, 2)


def cem(world, probs, T, t, ego, tracks, start, warm, rng, opt, value_fn) -> np.ndarray:
    """Sampling-based maximisation over the hover target (same optimiser and budget for every value function):
    a coarse 12 m grid for global coverage, then CEM_ITERS - 1 cross-entropy refinements of CEM_M samples."""
    c = world.centre
    lo, hi = c - 70.0, c + 70.0
    w_fly = opt.get("w_fly", W_FLY)
    best_t, best_v = start.copy(), -np.inf
    smp = np.vstack([start[None, :], warm[None, :], c[None, :] + _GRID])
    for it in range(CEM_ITERS):
        vals = value_fn(world, probs, T, t, ego, tracks, start, smp, opt)
        if w_fly > 0.0:      # regulariser of the paper's UAV objective: prefer the shorter flight / previous target
            vals = vals - w_fly * (np.linalg.norm(smp - start[None, :], axis=1) + np.linalg.norm(smp - warm[None, :], axis=1))
        order = np.argsort(-vals)
        if vals[order[0]] > best_v:
            best_v, best_t = float(vals[order[0]]), smp[order[0]].copy()
        elite = smp[order[:CEM_ELITE]]
        mean, std = elite.mean(axis=0), np.clip(elite.std(axis=0), 3.0, 12.0)
        smp = np.clip(mean + std * rng.standard_normal((CEM_M, 2)), lo, hi)
        smp[0], smp[1] = best_t, warm
    if best_v <= 1e-9 and value_fn is not ig_scene_value:
        v0 = value_fn(world, probs, T, t, ego, tracks, start, warm[None, :], opt)[0]
        return warm.copy() if v0 > 1e-9 else world.centre.copy()
    return best_t


def todo(rt: Route, s: float) -> list:
    return [st for st in rt.order if s <= st.s_cp + CP_HALF] or [rt.order[-1]]


def heuristic_target(world: World, pol: dict, t: float, ego: EgoState, T: dict) -> np.ndarray:
    kind = pol["kind"]
    r_uav = pol.get("r_uav", R_UAV)
    rt = world.routes[ego.route]                      # the rules are given the true maneuver
    if kind == "center":
        return world.centre.copy()
    if kind == "static":
        return np.asarray(pol["xy"], dtype=float)
    if kind == "escort":
        return rt.ego_xy(min(ego.s + pol.get("lead", 15.0), rt.s_grid[-1]))[0]
    rem = todo(rt, ego.s)
    if kind == "hover":
        st = rem[0]
        return st.cells_[int(r_uav), :2].copy() if st.kind == "car" else st.cells_[10, :2].copy()
    if kind == "rr":
        st = rem[int(t // pol["dwell"]) % len(rem)]
        return st.cells_[int(r_uav), :2].copy() if st.kind == "car" else st.cells_[10, :2].copy()
    if kind == "ttc":
        st = rem[0]
        tau = (st.s_cp - ego.s) / max(ego.v, 2.0)
        return st.cells_[int(np.clip(ASSUMED_V[st.kind] * tau, 0, 60)), :2].copy()
    if kind == "bottleneck":
        for st in rem:
            need = float(rt.clear(ego.s, ego.v, rt.zone[st.name][1])[0]) + MARGIN
            if t_phantom(st, T[st.name][None, :], t)[0] >= need + 1.0:
                continue
            unc = T[st.name] <= t + TICK
            if not unc.any():
                continue
            z = int(np.argmin(np.where(unc, st.tau, INF)))
            for _ in range(int(0.5 * r_uav)):
                z = st.up[z]
            return st.xy[z].copy()
        return world.centre.copy()
    raise ValueError(kind)


POLICIES = {
    "Ego-only": None,
    "Full-info": "full",
    # passive / infrastructure-like
    "Escort": dict(kind="escort", lead=15.0),
    "Hover-center": dict(kind="center"),
    "Static*": dict(kind="static"),                       # best fixed vantage point in hindsight (xy set per scene)
    "Static-nom": dict(kind="static"),                    # ... tuned for the nominal condition, used elsewhere
    "Static-x": dict(kind="static"),                      # ... tuned for the other maneuver
    # conflict-zone rules
    "CZ-next": dict(kind="hover"),
    "CZ-RR": dict(kind="rr", dwell=2.0),
    "CZ-TTC": dict(kind="ttc"),
    "T-greedy": dict(kind="bottleneck"),
    # information gain
    "Scene-IG": dict(kind="igs", opt={}),
    "Lane-IG": dict(kind="ig", opt={}),
    # proposed
    "X-VAO": dict(kind="tv", opt={}),
    "X-VAO-S": dict(kind="ov", opt={"w_fly": 0.0}),        # (its value has no metric scale: no flight regulariser)
    # ablations
    "X-VAO -TV": dict(kind="tv", opt={"tv": False}),
    "X-VAO -graph": dict(kind="tv", opt={"graph": False}),
    "X-VAO-S gauss": dict(kind="ov", opt={"beta": "gauss", "w_fly": 0.0}),
    "X-VAO-S -beta": dict(kind="ov", opt={"beta": "one", "w_fly": 0.0}),
    "X-VAO modes": dict(kind="tv", opt={"modes": ((0.65, 8.0), (0.25, 4.0), (0.10, 1.0))}),
    "X-VAO modes-unif": dict(kind="tv", opt={"modes": ((1 / 3, 8.0), (1 / 3, 4.0), (1 / 3, 1.0))}),
    "X-VAO h24": dict(kind="tv", opt={"h": 24}),
    "X-VAO s0": dict(kind="tv", opt={"w_slack": 0.0}),
    "X-VAO s3": dict(kind="tv", opt={"w_slack": 3.0}),
    "X-VAO s1 h24": dict(kind="tv", opt={"h": 24}),
    "X-VAO s3 h24": dict(kind="tv", opt={"w_slack": 3.0, "h": 24}),
    "X-VAO lam60": dict(kind="tv", opt={"lam": 60.0}),
    "X-VAO h32": dict(kind="tv", opt={"h": 32}),
    # intent (only differs from X-VAO when the world has several candidate maneuvers)
    "X-VAO unif": dict(kind="tv", opt={}, intent="uniform"),
    "X-VAO infer": dict(kind="tv", opt={}, intent="infer"),
    "X-VAO wrong": dict(kind="tv", opt={}, intent="wrong"),
    "X-VAO prior": dict(kind="tv", opt={}, intent="prior"),
}


class UavPolicy:
    """Per-episode planner state (warm start, scene-IG memory) around the stateless value functions."""

    def __init__(self, world: World, name: str, seed: int, overrides: dict | None = None):
        spec = POLICIES[name]
        self.world, self.name = world, name
        self.pol = None
        if isinstance(spec, dict):
            self.pol = dict(spec)
            if "opt" in self.pol:
                self.pol["opt"] = dict(self.pol["opt"])
            for k, v in (overrides or {}).items():
                if k in ("r_uav", "v_uav"):
                    if "opt" in self.pol:
                        self.pol["opt"][k] = v
                    self.pol[k] = v
                else:
                    self.pol[k] = v
        self.rng = np.random.default_rng(20_000 + seed)
        self.warm = world.centre.copy()
        self.last_seen = None if world.scene_xy is None else np.full(len(world.scene_xy), -INF)
        self.scene_ig = 0

    def observe_scene(self, t: float, uav_xy: np.ndarray | None, ego_xy: np.ndarray, r_seen: float) -> None:
        """Scene-wide bookkeeping (same simplified sensor model in the 2-D reference and in CARLA)."""
        if self.last_seen is None:
            return
        xy = self.world.scene_xy
        near = np.sum((xy - ego_xy[None, :]) ** 2, axis=1) <= EGO_NEAR ** 2
        if uav_xy is not None:
            fp = np.sum((xy - uav_xy[None, :]) ** 2, axis=1) <= r_seen ** 2
            self.scene_ig += int((fp & ~near & (t - self.last_seen > STALE_S)).sum())
            self.last_seen[fp] = t
        self.last_seen[near] = t

    def plan(self, T: dict, t: float, ego: EgoState, agents: list, uav_xy: np.ndarray) -> tuple[np.ndarray, float]:
        pol = self.pol
        t0 = time.perf_counter()
        if pol["kind"] in VALUE_FN:
            opt = pol["opt"]
            if pol["kind"] == "igs":
                opt = dict(opt, _last_seen=self.last_seen)
            target = cem(self.world, route_probs(self.world, pol, ego), T, t, ego, tracks_of(self.world, agents, t),
                         uav_xy, self.warm, self.rng, opt, VALUE_FN[pol["kind"]])
            self.warm = target
        else:
            target = heuristic_target(self.world, pol, t, ego, T)
        return np.asarray(target, dtype=float), 1000.0 * (time.perf_counter() - t0)
