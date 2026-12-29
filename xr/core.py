"""Lane-graph core for the CARLA-Air crossroad (first version; ``xv.core`` builds on it).

"S6" in the comments below is the 2-D prototype this module was ported from; the prototype is not
part of this repository. Everything here is pure numpy and follows S6 line by line (same constants, same
T-field propagation, same certificate / risk speed laws, same yield logic, same
UAV policies and CEM). Only the scene is data instead of module globals:

* ``Net``      one conflict stream: main chain (cell d = distance to the conflict
               point) plus feeder chains, travel times to the conflict point
* ``Scene``    the ego path on an s-grid, the streams, the ego's own visibility
               table (s-grid index x cell, from CARLA ray casts or S6's 2-D test)
* ``ego_step`` returns the ego acceleration command (S6 integrates it itself; in
               CARLA it becomes the speed target of the physical vehicle)

"""

from __future__ import annotations

import time
from dataclasses import dataclass, field

import numpy as np

# ---------------- constants (as in the S6 prototype) ----------------
CP_HALF = 2.5
D_MAX = 120
D = np.arange(D_MAX + 1, dtype=float)
TICK = 0.5                     # sensing / UAV replanning period [s]
DT = 0.1                       # ego control step [s]
V_NOM = 8.0
RISK_DROP = 0.6
PREVIEW_S = 3.0
WINDOW_S = 1.0
A_COMF, A_ACC, A_EMERG, J_MAX = 2.0, 1.5, 8.0, 3.0
INTENTS = {"proceed": (0.65, 8.0), "yield": (0.25, 4.0), "abort": (0.10, 1.0)}
R_UAV = 22.0                   # planner's footprint radius (S6); CARLA executes the real camera
V_UAV = 15.0
CEM_M, CEM_ITERS, CEM_ELITE = 64, 3, 8
V_CRAWL = 1.0
MARGIN = 0.25
LAMBDA_EXP = 600.0
H_STEPS = 16
ASSUMED_V = {"car": 9.0, "ped": 1.3}
INF = np.inf
N_CZ = int(np.ceil(CP_HALF)) + 1
LAT_ACC = 3.5                  # curvature speed cap: S5's V_TURN = 5.5 m/s on R = 8.75 m


def t_travel(dist, v0):
    dist = np.maximum(dist, 0.0)
    v0 = np.clip(v0, 0.0, V_NOM)
    t1 = (V_NOM - v0) / A_ACC
    d1 = (v0 + V_NOM) / 2.0 * t1
    ta = (-v0 + np.sqrt(v0 ** 2 + 2.0 * A_ACC * dist)) / A_ACC
    return np.where(dist <= d1, ta, t1 + (dist - d1) / V_NOM)


def time_to(s_target: float, s: float, v: float) -> float:
    return (s_target - s) / max(v, 2.0)


def rollout(start: np.ndarray, targets: np.ndarray, h: int) -> np.ndarray:
    """Planner's UAV model: straight line to the target at V_UAV (S4/S6)."""
    delta = targets - start[None, :]
    dist = np.linalg.norm(delta, axis=1)
    unit = np.where(dist[:, None] > 1e-9, delta / np.maximum(dist[:, None], 1e-9), 0.0)
    travelled = np.minimum(V_UAV * TICK * np.arange(h + 1)[None, :], dist[:, None])
    return start[None, None, :] + travelled[:, :, None] * unit[:, None, :]


# ---------------- road graph ----------------

@dataclass
class Net:
    """A conflict stream: main chain (d = 0..D_MAX) plus feeder chains (S6 ``Net``)."""
    name: str
    kind: str
    vmin: float
    vmax: float
    s_cp: float
    cells_: np.ndarray                      # (D_MAX+1, 2) main chain xy, cell d at d m upstream of the CP
    feeders: list = field(default_factory=list)   # dicts: join, xy (L, 2), vmax, v_true, name
    label: str = ""
    v_true: tuple = (7.0, 11.0)                   # speed range of real hidden road users

    def __post_init__(self):
        nm = len(D)
        assert self.cells_.shape[0] == nm, self.cells_.shape
        self.nm = nm
        xs, r, tau, self.fsl = [self.cells_[:, :2]], [D.copy()], [D / self.vmax], []
        off = nm
        for f in self.feeders:
            L = len(f["xy"])
            k = np.arange(L)
            xs.append(np.asarray(f["xy"])[:, :2])
            r.append(f["join"] + 1.0 + k)
            tau.append(f["join"] / self.vmax + (k + 1.0) / f["vmax"])
            self.fsl.append((slice(off, off + L), int(f["join"]), 1.0 / f["vmax"]))
            off += L
        self.xy = np.concatenate(xs)
        self.r = np.concatenate(r)
        self.tau = np.concatenate(tau)
        self.n = off
        self.up = np.arange(self.n) + 1
        self.up[nm - 1] = nm - 1
        for sl, _, _ in self.fsl:
            self.up[sl.stop - 1] = sl.stop - 1

    @property
    def cp(self) -> np.ndarray:
        return self.cells_[0, :2]

    def propagate(self, seed: np.ndarray, t: float) -> np.ndarray:
        """seed (M, N) -> T (M, N): min over sources of seed + travel time (tree towards the CP)."""
        out = np.empty_like(seed)
        main = seed[:, :self.nm].copy()
        for sl, j, dtf in self.fsl:
            s = seed[:, sl].copy()
            s[:, -1] = np.minimum(s[:, -1], t + dtf)          # traffic from beyond the map edge
            k = np.arange(s.shape[1]) * dtf
            tf = np.minimum.accumulate((s + k)[:, ::-1], axis=1)[:, ::-1] - k
            out[:, sl] = tf
            main[:, j] = np.minimum(main[:, j], tf[:, 0] + dtf)
        dtm = 1.0 / self.vmax
        main[:, -1] = np.minimum(main[:, -1], t + dtm)
        k = np.arange(self.nm) * dtm
        out[:, :self.nm] = np.minimum.accumulate((main + k)[:, ::-1], axis=1)[:, ::-1] - k
        return out

    def cell(self, r: float, route: int) -> int | None:
        if route < 0 or r <= self.feeders[route]["join"] + 0.5:
            i = int(round(r))
            return i if 0 <= i <= D_MAX else None
        f = int(round(r - self.feeders[route]["join"] - 1.0))
        sl = self.fsl[route][0]
        return sl.start + f if 0 <= f < sl.stop - sl.start else None

    def chain_of(self, i: int) -> slice:
        if i < self.nm:
            return slice(0, self.nm)
        for sl, _, _ in self.fsl:
            if sl.start <= i < sl.stop:
                return sl
        raise IndexError(i)


def zone(st) -> tuple[float, float]:
    return st.s_cp - CP_HALF - 0.5, st.s_cp + CP_HALF + 4.0


@dataclass
class Scene:
    variant: str
    lanes: list
    s_grid: np.ndarray                      # ego s-grid (0.5 m)
    path_xy: np.ndarray                     # (len(s_grid), 2)
    cap: np.ndarray                         # path speed cap on s_grid
    s_exit: float
    centre: np.ndarray                      # hover-centre target (junction centre)
    vis: dict = field(default_factory=dict)        # name -> (len(s_grid), n) bool: ego's own view
    later: dict = field(default_factory=dict)
    cap_fn: object = None                          # optional exact cap(s) (S6 test); default: interpolate `cap`

    def __post_init__(self):
        order = sorted(self.lanes, key=lambda l: l.s_cp)
        for i, st in enumerate(order):
            chain, end = [], zone(st)[1]
            for nx in order[i + 1:]:
                z0, z1 = zone(nx)
                if z0 >= end:
                    break
                chain.append(nx.name)
                end = max(end, z1)
            self.later[st.name] = chain

    def idx(self, s):
        return np.clip(np.round((np.asarray(s) - self.s_grid[0]) / 0.5).astype(int), 0, len(self.s_grid) - 1)

    def path_cap(self, s: np.ndarray) -> np.ndarray:
        if self.cap_fn is not None:
            return self.cap_fn(np.asarray(s, dtype=float))
        return np.interp(np.asarray(s, dtype=float), self.s_grid, self.cap)

    def ego_xy(self, s) -> np.ndarray:
        s = np.atleast_1d(np.asarray(s, dtype=float))
        return np.stack([np.interp(s, self.s_grid, self.path_xy[:, 0]),
                         np.interp(s, self.s_grid, self.path_xy[:, 1])], axis=-1)


def curvature_cap(s: np.ndarray, kappa: np.ndarray) -> np.ndarray:
    """Speed cap from path curvature with a comfortable braking preview (generalises S5's path_cap)."""
    v_k = np.minimum(V_NOM, np.sqrt(LAT_ACC / np.maximum(kappa, 1e-6)))
    cap = v_k.copy()
    # backward pass: v(s)^2 <= v(s')^2 + 2 * 0.8 * A_COMF * (s' - s)
    for i in range(len(s) - 2, -1, -1):
        cap[i] = min(cap[i], np.sqrt(cap[i + 1] ** 2 + 2.0 * 0.8 * A_COMF * (s[i + 1] - s[i])))
    return cap


def todo(sc: Scene, s: float) -> list:
    return sorted([st for st in sc.lanes if s <= st.s_cp + CP_HALF], key=lambda st: st.s_cp) or [sc.lanes[-1]]


def hold_point(sc: Scene, st, s_ego: float, s_hold: float) -> float:
    for other in sorted(sc.lanes, key=lambda l: l.s_cp):
        if other.s_cp >= st.s_cp:
            break
        z0, z1 = zone(other)
        if z0 < s_hold <= z1 and s_ego <= z0:
            line = other.s_cp - CP_HALF - 3.0
            s_hold = min(s_hold, line if s_ego <= line else z0)
    return s_hold


def hold_point_vec(sc: Scene, st, s: np.ndarray, s_hold: float) -> np.ndarray:
    out = np.full(len(s), s_hold)
    for other in sorted(sc.lanes, key=lambda l: l.s_cp):
        if other.s_cp >= st.s_cp:
            break
        z0, z1 = zone(other)
        line = other.s_cp - CP_HALF - 3.0
        move = (z0 < out) & (out <= z1) & (s <= z0)
        out = np.where(move, np.minimum(out, np.where(s <= line, line, z0)), out)
    return out


# ---------------- controllers on T ----------------

def t_phantom(st: Net, T: np.ndarray, t: float) -> np.ndarray:
    return np.maximum(0.0, T[:, :N_CZ].min(axis=1) - t)


def risk_batch(sc: Scene, Tb: dict, s, v, t: float) -> np.ndarray:
    m = len(s)
    risk = np.zeros(m)
    for st in sc.lanes:
        unc = Tb[st.name] <= t
        active = s <= st.s_cp + CP_HALF
        tau = (st.s_cp - s) / np.maximum(v, 2.0)
        g = np.where(tau <= PREVIEW_S, 1.0, np.clip(1.0 - (tau - PREVIEW_S) / 2.0, 0.0, 1.0))
        lo = np.maximum(0.0, st.vmin * (tau - WINDOW_S))
        hi = np.minimum(D_MAX, st.vmax * (tau + WINDOW_S))
        band = (st.r[None, :] >= np.ceil(lo)[:, None]) & (st.r[None, :] <= np.floor(hi)[:, None])
        nb = band.sum(axis=1)
        frac = (band & unc).sum(axis=1) / np.maximum(nb, 1)
        risk += np.where(active & (nb > 0), g * frac, 0.0)
    return np.minimum(1.0, risk)


def vref_batch(sc: Scene, Tb: dict, s, v, ctrl: str, t: float) -> np.ndarray:
    if ctrl == "risk":
        out = V_NOM * (1.0 - RISK_DROP * risk_batch(sc, Tb, s, v, t))
    else:
        out = np.full(len(s), V_NOM)
        oks = {st.name: t_travel(st.s_cp + CP_HALF + 4.0 - s, v) + MARGIN <= t_phantom(st, Tb[st.name], t)
               for st in sc.lanes}
        for st in sc.lanes:
            s_commit = st.s_cp - CP_HALF - 0.5
            s_out = st.s_cp + CP_HALF + 4.0
            ok = oks[st.name]
            for nx in sc.later[st.name]:
                ok = ok & oks[nx]
            hold = hold_point_vec(sc, st, s, s_commit)
            stop_lim = np.maximum(V_CRAWL, np.sqrt(2.0 * 0.8 * A_COMF * np.maximum(0.0, hold - s)))
            out = np.where(s < s_out, np.minimum(out, np.where(ok, V_NOM, stop_lim)), out)
    return np.minimum(out, sc.path_cap(s))


# ---------------- ego (yield logic of S5/S6, returns the acceleration command) ----------------

@dataclass
class EgoState:
    s: float = 0.0
    v: float = V_NOM
    a: float = 0.0
    yielding: bool = False
    emergency: bool = False


@dataclass
class Agent:
    lane: str
    speed: float
    d0: float
    route: int = -1
    detected_at: float = float("nan")

    def d(self, t: float) -> float:
        return self.d0 - self.speed * t


def ego_accel(sc: Scene, ego: EgoState, v_ref: float, agents: list, t: float, dt: float = DT) -> float:
    """S5's ego_step without the integration: the jerk-limited acceleration command for this step."""
    lanes = {l.name: l for l in sc.lanes}
    must_yield, stop_s, escape = False, None, False
    for ag in agents:
        if np.isnan(ag.detected_at) or ag.d(t) < -3.0:
            continue
        st = lanes[ag.lane]
        if ego.s > st.s_cp + CP_HALF + 4.0:
            continue
        a_in = (ag.d(t) - CP_HALF) / ag.speed
        a_out = (ag.d(t) + CP_HALF + 3.0) / ag.speed
        e_in = time_to(st.s_cp - CP_HALF, ego.s, ego.v)
        e_out = time_to(st.s_cp + CP_HALF + 4.0, ego.s, ego.v)
        if not (a_in - WINDOW_S < e_out and e_in < a_out + WINDOW_S):
            continue
        s_commit = st.s_cp - CP_HALF - 0.5
        if ego.s > s_commit and (ego.v > 1.0 or ego.s > st.s_cp - 1.0):
            escape = True
            continue
        s_stop = st.s_cp - CP_HALF - 3.0
        if ego.s > s_stop:
            s_stop = max(s_commit, ego.s)
        s_stop = hold_point(sc, st, ego.s, s_stop)
        must_yield = True
        stop_s = s_stop if stop_s is None else min(stop_s, s_stop)
    if must_yield:
        ego.yielding = True
        d_stop = max(stop_s - ego.s, 0.05)
        need = ego.v ** 2 / (2.0 * d_stop)
        if need > 0.8 * A_COMF or d_stop < 1.0:
            a = -min(A_EMERG, need)
            ego.emergency = ego.emergency or need > A_COMF + 1e-6
            if d_stop <= 0.1 and ego.v < 1.0:
                a = -ego.v / dt
            return a
        v_ref = min(v_ref, float(np.sqrt(2.0 * 0.8 * A_COMF * d_stop)))
    else:
        ego.yielding = False
        ego.emergency = False
        if escape:
            v_ref = max(v_ref, float(sc.path_cap(np.array([ego.s]))[0]))
    a_des = float(np.clip((v_ref - ego.v) / dt, -A_COMF, A_ACC))
    return float(np.clip(a_des, ego.a - J_MAX * dt, ego.a + J_MAX * dt))


def ego_step(sc: Scene, ego: EgoState, v_ref: float, agents: list, t: float) -> None:
    """S5/S6 ideal ego (used by the 2-D reference and the tests)."""
    a = ego_accel(sc, ego, v_ref, agents, t)
    ego.a = a
    ego.v = max(0.0, ego.v + a * DT)
    ego.s += ego.v * DT


# ---------------- UAV policies ----------------

def _footprint(pos: np.ndarray, st: Net, r_uav: float) -> np.ndarray:
    return np.sum((pos[:, :, None, :] - st.xy[None, None, :, :]) ** 2, axis=-1) <= r_uav ** 2


def tv_value(sc: Scene, T: dict, t: float, ego: EgoState, start, targets, ctrl: str, opt: dict) -> np.ndarray:
    h_steps = opt.get("h", H_STEPS)
    tv, graph, lam = opt.get("tv", True), opt.get("graph", True), opt.get("lam", LAMBDA_EXP)
    r_uav = opt.get("r_uav", R_UAV)
    m = len(targets) + 1
    pos = rollout(start, targets, h_steps)[:, 1:, :]
    vis, Tb, blind = {}, {}, {}
    for st in sc.lanes:
        w = _footprint(pos, st, r_uav)
        vis[st.name] = np.concatenate([w, np.zeros((1,) + w.shape[1:], dtype=bool)], axis=0)
        T0 = T[st.name].copy()
        b = np.zeros(st.n, dtype=bool)
        b[st.nm:] = not graph
        blind[st.name] = b
        T0[b] = INF
        Tb[st.name] = T0
    value = np.zeros(m)
    for _, (pk, vcap) in INTENTS.items():
        if opt.get("uniform"):
            pk = 1.0 / len(INTENTS)
        Tr = {n: np.repeat(a[None, :], m, axis=0) for n, a in Tb.items()}
        s = np.full(m, ego.s)
        v = np.full(m, min(ego.v, max(vcap, ego.v)))
        acc = np.zeros(m)
        for h in range(h_steps):
            th = t + (h + 1) * TICK if tv else t
            i_s = sc.idx(s)
            for st in sc.lanes:
                n = st.name
                seen = vis[n][:, h, :] | sc.vis[n][i_s] | blind[n][None, :]
                Tr[n] = st.propagate(np.where(seen, INF, np.maximum(Tr[n], th)), th)
            vr = np.minimum(vcap, vref_batch(sc, Tr, s, v, ctrl, th))
            v = np.clip(vr, v - A_COMF * TICK, v + A_ACC * TICK)
            s = s + v * TICK
            exposed = np.zeros(m, dtype=bool)
            for st in sc.lanes:
                s_out = st.s_cp + CP_HALF + 4.0
                inside = (s > st.s_cp - CP_HALF - 0.5) & (s < s_out)
                exposed |= inside & (t_travel(s_out - s, v) > t_phantom(st, Tr[st.name], th))
            acc += s - lam * exposed
        value += pk * (acc - acc[-1])
    return value[:-1]


def ig_value(sc: Scene, T: dict, t: float, ego: EgoState, start, targets, ctrl: str, opt: dict) -> np.ndarray:
    """B4 generic information gain with X-VAO-T's candidates and budget: expected number of
    uncertain road-graph cells (T(x) <= t) the UAV observes over the horizon, each counted once,
    with certificates ageing in the rollout. Task-agnostic: no ego, no intent, no exposure."""
    h_steps = opt.get("h", H_STEPS)
    r_uav = opt.get("r_uav", R_UAV)
    m = len(targets) + 1
    pos = rollout(start, targets, h_steps)[:, 1:, :]
    gain = np.zeros(m)
    for st in sc.lanes:
        w = np.concatenate([_footprint(pos, st, r_uav), np.zeros((1, h_steps, st.n), dtype=bool)], axis=0)
        Tr = np.repeat(T[st.name][None, :], m, axis=0)
        counted = np.zeros((m, st.n), dtype=bool)
        for h in range(h_steps):
            th = t + (h + 1) * TICK
            unc = Tr <= th
            new = w[:, h, :] & unc & ~counted
            gain += new.sum(axis=1)
            counted |= new
            Tr = st.propagate(np.where(w[:, h, :], INF, np.maximum(Tr, th)), th)
    return gain[:-1] - gain[-1]


def cem(sc, T, t, ego, start, warm, rng, ctrl, opt, value_fn=tv_value, bound: np.ndarray | None = None) -> np.ndarray:
    """S6 ``cem_t`` (candidates relative to the scene centre, +/- 70 m box)."""
    c = sc.centre
    lo, hi = (c - 70.0, c + 70.0) if bound is None else bound
    mean, std = warm.copy(), np.array([25.0, 25.0])
    best_t, best_v = start.copy(), -np.inf
    for _ in range(CEM_ITERS):
        smp = np.clip(mean + std * rng.standard_normal((CEM_M, 2)), lo, hi)
        smp[0], smp[1] = start, warm
        vals = value_fn(sc, T, t, ego, start, smp, ctrl, opt)
        order = np.argsort(-vals)
        if vals[order[0]] > best_v:
            best_v, best_t = float(vals[order[0]]), smp[order[0]].copy()
        elite = smp[order[:CEM_ELITE]]
        mean, std = elite.mean(axis=0), np.maximum(elite.std(axis=0), [3.0, 3.0])
    if best_v <= 1e-9:
        return sc.centre.copy()
    return best_t


def heuristic_target(sc: Scene, pol: dict, t: float, ego: EgoState, T: dict) -> np.ndarray:
    kind = pol["kind"]
    r_uav = pol.get("r_uav", R_UAV)
    if kind == "center":
        return sc.centre.copy()
    rem = todo(sc, ego.s)
    if kind == "hover":
        st = rem[0]
        return st.cells_[int(r_uav), :2].copy() if st.kind == "car" else st.cells_[10, :2].copy()
    if kind == "rr":
        st = rem[int(t // pol["dwell"]) % len(rem)]
        return st.cells_[int(r_uav), :2].copy() if st.kind == "car" else st.cells_[10, :2].copy()
    if kind == "ttc":
        st = rem[0]
        tau = time_to(st.s_cp, ego.s, ego.v)
        return st.cells_[int(np.clip(ASSUMED_V[st.kind] * tau, 0, 60)), :2].copy()
    if kind == "bottleneck":
        for st in rem:
            need = float(t_travel(st.s_cp + CP_HALF + 4.0 - ego.s, max(ego.v, 2.0))) + MARGIN
            if t_phantom(st, T[st.name][None, :], t)[0] >= need + 1.0:
                continue
            unc = T[st.name] <= t + TICK
            if not unc.any():
                continue
            z = int(np.argmin(np.where(unc, st.tau, INF)))
            for _ in range(int(0.5 * r_uav)):
                z = st.up[z]
            return st.xy[z].copy()
        return sc.centre.copy()
    raise ValueError(kind)


POLICIES = {
    "Ego-only": None,
    "Hover-center": dict(kind="center"),
    "B5 CZ-hover": dict(kind="hover"),
    "B6 RR-2s": dict(kind="rr", dwell=2.0),
    "B7 TTC": dict(kind="ttc"),
    "B4 IG": dict(kind="ig", opt={}),
    "B8-T bottleneck": dict(kind="bottleneck"),
    "X-VAO-T": dict(kind="tv", opt={}),
    "X-VAO-T -TV": dict(kind="tv", opt={"tv": False}),
    "X-VAO-T -graph": dict(kind="tv", opt={"graph": False}),
    "X-VAO-T unif": dict(kind="tv", opt={"uniform": True}),
    "X-VAO-T lam60": dict(kind="tv", opt={"lam": 60.0}),
    "Full-info": "full",
}


def plan_uav(sc: Scene, pol, T: dict, t: float, ego: EgoState, uav_xy: np.ndarray, warm: np.ndarray,
             rng: np.random.Generator, ctrl: str) -> tuple[np.ndarray, float]:
    """One 2 Hz planning step: returns (target xy, wall-clock planning time in ms)."""
    t0 = time.perf_counter()
    if pol["kind"] == "tv":
        target = cem(sc, T, t, ego, uav_xy, warm, rng, ctrl, pol["opt"], value_fn=tv_value)
    elif pol["kind"] == "ig":
        target = cem(sc, T, t, ego, uav_xy, warm, rng, ctrl, pol["opt"], value_fn=ig_value)
    else:
        target = heuristic_target(sc, pol, t, ego, T)
    return np.asarray(target, dtype=float), 1000.0 * (time.perf_counter() - t0)
