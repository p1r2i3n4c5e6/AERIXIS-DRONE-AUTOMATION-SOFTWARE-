# In-flight avoidance — stage 5: 2.5 m, shared points one by one, automatic pass side (2026-11-11)

Operator request: 2.5 m between drones in the AI avoidance and in path planning; when waypoints are
too close the paths are made automatically; several drones reaching the same point go through one by
one after slowing down; the pass side (left or right) is decided automatically by where the other
drone is, on the shortest curve; retrain the learning for every situation in the mesh.

Everything here is from the encounter simulator (`as2_rescue_avoidance`, all drones at one height,
mesh delays and GNSS error modelled) plus unit tests. It has not flown on real aircraft, and two real
drones have never flown together.

## What 2.5 m means in the air

`minimum_separation_m: 2.5` is the distance wanted between two drones with an RTK fix. The separation
gate and the avoidance add, for every pair, both drones' reported GNSS error and the distance both can
fly while a mesh message is in the air:

| situation | distance the avoidance keeps |
|---|---|
| RTK fix (0.1 m), base-station mesh, both at 1.5 m/s | about 4.5 m while moving, about 3.5 m near standstill |
| RTK fix, LoRa (messages ~1 s old) | about 7 m while moving |
| ordinary GNSS (1.5 m reported error each) | about 7 m and more |

So with ordinary GPS (the RTK receiver without corrections is ordinary GPS) the drones keep more than
2.5 m by themselves. Heights: return heights still step by at least 3 m, and a drone up to 4 m
higher or lower is steered around (the gate's vertical rule), not only one within 2.5 m.

## What changed

1. **2.5 m rule** in the simulator (`sim.RTK25`), the onboard profile (`aircraft.yaml`), the onboard
   panel default, SITL (`SEPARATION=2.5`), the planner (`DEFAULT_CORRIDOR_M`) and the GCS Plan page.
2. **Pass side** (`coordinate.py`, `SIDE_PREFERENCE_M`): the drone that goes around another takes the
   side with the shorter curve, given where the other drone is; right-hand only when it sits on the
   lane line. Before: right-hand unless the left was 4 m shorter. The side is still chosen once per
   curve and never flipped (no weaving), and never out of the planning area.
3. **Same point, one by one**: unchanged rule, the lower drone number goes first and the others
   slow down on their own lanes (every drone computes the same order, also with radio delay). New: a
   drone waiting for a queue at its waypoint waits up to 30 s (was 10 s) before ending the leg a few
   metres short; fleets with wide separations keep 10 s (a queue of four at 10 m takes minutes).
4. **Waypoints too close in the plan**: lanes of two drones closer than the corridor are no longer
   refused; the later drone leaves out its boundary lane(s) (`corridor_trim_lanes` in the plan).
5. **Height band** of the avoidance follows the gate's vertical rule (see above).
6. **Three new situation families** in the simulator, used for tuning, training and evaluation:
   `same_point` (2–4 drones share a waypoint and reach it together), `same_goal` (2–3 routes end at
   the same point), `close_lanes` (parallel lanes 0.3–2.4 m apart, opposite or side by side).
7. **Pilot at every separation: the rule-based planner** ("coordinated"; `avoidance_policy: auto`).
   The learned brain is still selectable (`avoidance_policy: brain`).

## Learning that was run

| method | what | result |
|---|---|---|
| Cross-entropy policy search (`tune.py`, 8 x 16 candidates, 2.5 m + 3 m, nine families) | the planner's seven parameters | score 7.07 -> 6.44 on its own seeds, but on 810 unseen encounters: thinner margin (2.67 m vs 2.82 m) and more waypoints ended short (10 vs 4). **Not adopted**; `models/coordinated_v2.json` kept for the record |
| PPO, run v5 (300 iterations, 2.5 / 3 / 10 m, nine families, from v4) | the brain | narrower detours, more wobble, 2.56 m at a shared goal |
| PPO, run v6 (240 iterations, stronger closeness and wobble penalties, from v5) | the brain | more missions finished at 10 m, but passes on the LEFT in 6 of 90 head-on encounters at 10 m (v4: always right) and wobbles more. **Not adopted**; `models/brain_v5.npz`, `brain_v6.npz` kept |

`models/brain.npz` stays v4. Retraining did not beat it.

## Results on unseen encounters (seeds 400 000+, 30 per family and mesh link, 810 per row)

The planner at 2.5 m, by situation:

| situation | encounters | collisions | under 2.5 m | finished | closest | time vs. alone | sideways (mean) | reversals |
|---|---|---|---|---|---|---|---|---|
| head-on, same line | 90 | 0 | 0 | 90 | 4.61 m | x1.14 | 6.4 m | 2.2 |
| crossing | 90 | 0 | 0 | 90 | 4.62 m | x1.05 | 0.4 m | 0.2 |
| overtaking | 90 | 0 | 0 | 90 | 9.24 m | x1.27 | 5.2 m | 1.0 |
| drone orbiting on the path | 90 | 0 | 0 | 90 | 4.06 m | x1.07 | 1.5 m | 0.7 |
| 3–5 drones, random paths | 90 | 0 | 0 | 90 | 3.32 m | x1.09 | 2.9 m | 1.9 |
| lane ends of neighbouring squares | 90 | 0 | 0 | 90 | 4.52 m | x1.02 | 1.4 m | 2.1 |
| **same waypoint, 2–4 drones** | 90 | 0 | 0 | 90 | 2.87 m | x1.16 | 1.5 m | 0.6 |
| **same goal, 2–3 drones** | 90 | 0 | 0 | 90 | 3.54 m | x1.34 | 0.1 m | 0.1 |
| **lanes closer than 2.5 m** | 90 | 0 | 0 | 90 | 4.53 m | x1.12 | 3.8 m | 1.8 |
| all | 810 | 0 | 0 | 810 | 2.87 m | x1.14 | 2.6 m | 1.2 |

Planner against the brain versions:

| pilot, separation | collisions | under the separation | finished | closest | time | sideways | reversals |
|---|---|---|---|---|---|---|---|
| planner, 2.5 m | 0 | 0 | 810/810 | 2.87 m | x1.140 | 2.58 m | 1.2 |
| planner, 3 m | 0 | 0 | 810/810 | 3.49 m | x1.148 | 2.76 m | 1.3 |
| planner, 10 m | 0 | 0 | 810/810 | 10.44 m | x1.313 | 7.62 m | 2.8 |
| brain v4, 2.5 m | 0 | 0 | 810/810 | 3.78 m | x1.048 | 5.41 m | 9.6 |
| brain v5, 2.5 m | 0 | 0 | 810/810 | 3.76 m | x1.043 | 4.78 m | 12.0 |
| brain v6, 2.5 m | 0 | 0 | 810/810 | 2.98 m | x1.036 | 5.22 m | 12.8 |
| brain v4, 10 m | 0 | 3 | 787/810 | 9.71 m | x1.369 | 10.49 m | 22.4 |
| brain v5, 10 m | 0 | 4 | 789/810 | 9.55 m | x1.352 | 9.62 m | 26.8 |
| brain v6, 10 m | 0 | 3 | 794/810 | 9.62 m | x1.317 | 10.74 m | 25.8 |

Reading: the brain is about 9 % faster at 2.5 m (it does not wait, it bends), but flies twice the
sideways distance with ten times the reversals, and at 10 m it comes under the separation and leaves
missions unfinished in the shared-point situations. The planner never came under the separation.
(The 3 m row was run before the 30 s / 10 s wait rule was split; that rule does not act at 3 m.)

Raw episodes: `aerixis/collision_avoidance/as2_rescue_avoidance/results/stage5/`; table script `results/stage5_eval.py`.

## Limits

- A faster drone behind a slower one on the same lane follows it and does not overtake (x1.27).
- Head-on on one line the pass is about 6 m to the side at 2.5 m: the gate's margin for two moving
  drones plus 1 m, times the mesh delay. It is not a 2.5 m pass, and cannot be with radio delay.
- The order at a shared point is by drone number, not by who arrives first.
- Passing is sideways only. Height is never changed to pass.
- One closest approach of 2.87 m in 810 (a shared waypoint where a drone turned towards a waiting
  one): above 2.5 m, but inside the 3 m band.
