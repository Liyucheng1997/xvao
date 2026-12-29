# Design of the CARLA-Air junction study (as implemented in `xv/`)

Simulator setup, ray casting, actuation model and UAV kinematics come from `xr.live`; the decision layer is `xv.core`.

## 1 Scene (Town10HD junction 189, right-hand traffic)

Ego from the east on the inner lane; two candidate maneuvers sharing the approach (s = 0 is 43 m before the junction entry):

* **left** (unprotected left turn into the south leg): E cross traffic from the left, O oncoming through traffic, P pedestrians at the exit crosswalk.
* **straight**: E cross traffic from the left (conflict point on the straight path), N cross traffic from the right.

Only crossing conflicts are modelled. Occluders (placed by geometric criteria, independent of any result):
truck waiting to turn in the oncoming left-turn lane (hides O), two vans at the kerb of the exit leg (hide the sidewalk of P),
a bus halted at the far-side kerb of the north leg (hides N during the approach); **A** (`V1`) these; **B** (`V2`) + bus at E's stop line;
**C** (`V3`) = B + hidden side entries (O's second branch at the upstream T-junction, an alley feeding E).

Traffic per seed (shared by all methods): each stream carries one hidden road user with p = 0.5; cars U(6, 9.5) m/s
(bound 10 m/s = 30 km/h limit + 20 %), pedestrians U(1.0, 1.6) m/s (bound 2 m/s); arrival at the conflict point
s_cp/6 ± U(2.5) s; side entries p = 0.35 at 4-7 m/s. UAV start 5-20 m from the ego start, random direction.

## 2 Formulation ↔ code

| Paper object | Implementation |
|---|---|
| belief / unknown region, with prediction step | `T_t(c)`: earliest time a not-yet-observed road user can be at lane cell c (set-based occluded-agent prediction on the lane graph, incl. feeders); `update_T`: seen → ∞, unseen → max(T, t), propagate at the speed bound |
| time-indexed unknown region | C_unk(s) = {c : T_t(c) ≤ s} |
| reachable tube of maneuver a_k | route path + conflict zones [a_z, b_z] (front-bumper interval, swept body) |
| phantom demand of a_k (Eq. 11 with arrival support) | `blocking`: cells whose phantom mass reaches zone z before the ego clears it: max(T(c), t) + τ(c) < t + τ_z(s, v) + Δ |
| UGV law (Eq. 7 made explicit) | `vref`: proceed iff for the zone and the zones chained to it τ_z(s, v) + Δ ≤ φ_z = min_{c∈CZ} T(c) − t and no tracked road user conflicts; else the stop-capable speed √(2 a (h_z − s)), with creep-and-peek (phantom only) or a stop (tracked). Future phantom mass acts on the current command through φ_z and τ_z. |
| task cost J (Eq. 3) | −Σ_h s_h + λ Σ_h exposed_h (progress and uncertified occupancy of a conflict zone), λ = 600 |
| X(τ) (Eq. 13) | `tv_value`: Σ_k P(a_k) [J_k(∅) − J_k(τ)] by a closed-loop rollout per maneuver: UAV footprint ∪ the ego's own future view → T → `vref` → progress. Deterministic: under the set-based belief the free outcome is the only one that changes the plan (the occupied outcome is handled by the tracked-road-user rule). |
| overlap surrogate X̃ (Eq. 16) | `ov_value`: first-observed blocking cells × sensitivity (indicator "the nominal ego is held back by zone z", or the Gaussian of Eq. 17). Ablation. |
| UAV MPC (Eq. 18) | `cem`: 12 m grid + 2 cross-entropy refinements of 64 samples over the hover target, horizon 16 × 0.5 s, 2 Hz; flight regulariser 0.05 /m |
| intent prior P_t^g | `route_probs`: shared (one-hot true maneuver), uniform, inferred from motion (uniform until 8 m past the fork), wrong |

## 3 Methods (only the UAV target policy differs)

Ego-only · Escort (15 m ahead of the ego) · Hover-centre · CZ-next / CZ-RR (2 s) / CZ-TTC · T-greedy (nearest uncertain cell of the first uncertified zone) ·
Scene-IG · Lane-IG · **Static\*** (hindsight-optimal fixed point; tuning seeds 1000-1047, 6 m grid, 2-D reference) · **X-VAO** · Full-info (oracle).
Ablations: −ageing in the rollout, −side entries, overlap surrogate (two sensitivities), uniform speed modes.
Intent: X-VAO with shared / inferred / uniform / wrong maneuver, Static-x (point tuned for the other maneuver).
Shifted conditions: footprint 14 m, UAV 10 m/s, UAV start 60-100 m; Static-nom (nominal point) vs Static* (retuned) vs X-VAO (unchanged).

Fairness: one ground stack; same sensors, sensing period, UAV kinematics and start; Scene-IG, Lane-IG and X-VAO share optimiser, candidates and budget.

## 4 Metrics

crossing time (front bumper reaches s_exit), time saved vs Ego-only (paired), **fraction of the occlusion delay recovered**
(Ego-only − method)/(Ego-only − Full-info), exposure (front bumper in a zone that a not-yet-observed road user could reach before it is cleared),
hard braking (moving-phase peak deceleration > 2.5 m/s², 0.2 s central difference of measured speed, v ≥ 1 m/s), collision (OBB overlap), minimum gap,
task-relevant phantom cells resolved by the UAV (TR-Ph), lane-graph and scene-wide information gain, UAV flight distance, planning time (median, p95).
Statistics: paired by seed, 95 % bootstrap CI, Wilcoxon signed-rank vs X-VAO.

## 5 Reproduce

```bash
python -m xv.scene_build                      # scenes (offline)
experiments/r1_final/tune_all.sh              # Static* (2-D reference; needs the visibility cache, built by the first CARLA run)
python -m xv.supervise --plan all             # CARLA-Air batches (starts the simulator, resumable)
experiments/r1_final/run_2d.sh                # dense 2-D reference
python -m xv.analyze && python -m xv.figures
```
