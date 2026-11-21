# AERIXIS code map

> Folders (2026-11-13): the ground station is `~/aerixis_gcs` (frontend / backend / as2_link, see its README.md);
> the core is grouped by feature in `~/aerostack2/aerixis/`, upstream AeroStack2 in `~/aerostack2/framework/`
> (see `~/aerostack2/README_FOLDERS.md`). Package, node, topic and service names did not change.

How the whole system fits together: the ground station (GCS, `~/aerixis_gcs`), the AERIXIS core
(this repository, built on AeroStack2) and the rescue workspace (`rescue_ws`). Read this first, then
the detailed documents it points to. Written 2026-11-12. If code and this map disagree, trust the code
and fix the map.

## 1. The big picture

```
 LAPTOP (GCS)                                        DRONE (Raspberry Pi 5 + AI HAT)                    FLIGHT CONTROLLER
 ───────────────────────────────                     ──────────────────────────────────────────         ─────────────────
 Browser UI  (web/index.html, next.html)             as2_mavlink_gateway   gateway_node.py               PX4 1.17
   pages: Connect · Swarm start · Plan ·               MAVLink <-> AERIXIS core; arm/mode/takeoff
   Upload & start · Operations · Logs ·              as2_mission_manager   manager.py + server.py
   Diagnosis · Copilot chat                            stage / validate / start / cancel a tree
        │  HTTP /api/*                                as2_behavior_tree     BT runner (C++)  ──rescue/command──┐
 server.py  (GCS server)                                 Offboard, Arm, TakeOff ... + RescueAction nodes    │
   telemetry radio (MAVLink, serial / UDP) ──radio──► as2_rescue_runtime    runtime_node.py ◄──────────────┘
   fleet.py  (onboard API over radio_rpc)               engine.py (operations) + vision_ops.py (A8 moves)
   planner_bridge.py ─► as2_rescue_planner (vendor/)   motion_reference/* ─► AeroStack2 controller ──XRCE-DDS──► PX4
   llm_planner.py ─► llama-server (Copilot)          as2_a8_tracker        hybrid_tracker.py (YOLO + NanoTrack
   sim_control.py ─► PX4 SITL + Gazebo                  on the Hailo HAT), bridge_node.py (vision/*)
                                                     fc_guardian.py        RTL/LAND straight to PX4 if the core stops
                                                     mesh_bridge.py        drone-to-drone (LoRa / IP mesh)
```

* The laptop **plans**; each drone **executes** its own behaviour tree. A drone keeps flying (and
  returns safely) when the GCS or the radio is lost.
* Nothing the GCS sends is trusted blindly: every tree is re-validated onboard against the installed
  node registry and the route bundle (`as2_mission_manager/validation.py`,
  `as2_rescue_planner.mission.validate_route_bundle`).

## 2. One mission, end to end

| Step | Where | What happens |
|---|---|---|
| 1 Plan | `web/ui/js/page-plan.js` → `POST /api/plan/kml` → `planner_bridge.py` → `as2_rescue_planner/mission.py: plan_mission()` | KML area (or **no KML**: `local_area`, a square around the drones) is split between the drones (`coverage.py`), each drone gets a route bundle (`bundle.py`) and a behaviour tree (`trees.py` built-ins, `features.py` custom missions). |
| 2 Upload | `page-upload.js` → `POST /api/fleet/command {action: stage}` → `fleet.py` → radio → `as2_mission_manager/server.py` | The drone checks the XML against its node registry and the bundle (hashes, waypoints inside the area). |
| 3 Start | same path, `action: start` | `manager.py` starts the BT runner (`as2_behavior_tree_node`) with the staged tree. |
| 4 Fly | `as2_behavior_tree` | AeroStack2 nodes do Offboard / Arm / TakeOff / Land; rescue nodes (`RescueAction`, `rescue_nodes.hpp`) send JSON commands on `rescue/command`. |
| 5 Rescue moves | `as2_rescue_runtime/runtime_node.py` → `engine.py` → `vision_ops.py` | Survey legs, watch stations, approach overhead, geotag, orbit, **track at a distance + record video**, drops. Outputs go to `motion_reference/pose|twist`, the gimbal, the payload servo. |
| 6 Report | `rescue/state`, `rescue/result` → manager status → radio → GCS | Drone cards, BT log (`btlog.js`), mission-complete pop-ups (`missiondone.js`). |
| 7 Safety | `fc_guardian.py`, `SafetyGate`/`RecoverThenFail` in every tree | Unhealthy vehicle, low battery, geofence, lost mesh → return or land; core down → PX4 RTL/LAND directly. |

## 3. AERIXIS core (AeroStack2 packages in this repository)

| Package | Role | AERIXIS changes |
|---|---|---|
| `as2_core` | Base node, platform state machine, TF helpers | landing/disarm fixes, latest-transform fix |
| `as2_behavior_tree` | Behaviour-tree runner + node library | rescue nodes (`rescue_nodes.hpp`), person-detected condition, execution events (`execution.hpp`) |
| `as2_behaviors/as2_behaviors_motion` | TakeOff, Land, GoTo, FollowPath, FollowReference behaviours | timeouts, landing on PX4 detection |
| `as2_motion_controller` | PID / geometric controllers | hover as frozen reference (upstream) |
| `as2_motion_reference_handlers` | Pose/twist reference helpers used by the runtime | |
| `as2_state_estimator` | raw_odometry plugin | |
| `as2_python_api` | Python mission API | ROS 2 adapter fixes |
| `as2_mavlink_gateway` (AERIXIS) | MAVLink ⇄ core on the drone: heartbeat, arm (Offboard + Arm), mode, takeoff/land, fleet radio frames | refuses a GCS disarm in the air; arm/disarm run in a worker thread (no telemetry freeze) |
| `aerixis/flight_controller/as2_platform_pixhawk` | PX4 platform (XRCE-DDS bridge) | control ownership: no setpoints outside Offboard (v1.1.2) |

## 4. Rescue workspace (`rescue_ws/src`)

| Package | Files | Role |
|---|---|---|
| `as2_rescue_planner` | `mission.py` (entry: `plan_mission`, `local_area_kml`), `kml.py`, `geometry.py`, `coverage.py`, `bundle.py`, `trees.py`, `features.py`, `watch.py`, `cli.py` | KML (or local area) → per-drone bundles + XML trees. Pure Python; vendored into the GCS (`aerixis_gcs/tools/sync_planner.sh`). |
| `as2_mission_manager` | `manager.py`, `server.py`, `validation.py`, `observer.py`, `status_delta.py`, `events.py` | Onboard mission API: stage, validate, start, cancel, reconcile; radio-sized status. |
| `as2_rescue_runtime` | `runtime_node.py` (ROS), `engine.py` (operations), `vision_ops.py` (A8 moves), `safety.py`, `avoidance.py`, `swarm*.py`, `mesh_bridge.py`, `fc_guardian.py` + `guardian.py`, `fc_health_node.py`, `payload_node.py`, `gimbal_node.py`, `route_node.py`, `rtl.py`, `watch.py`, `geolocat*.py`, `track_logger.py` | Everything a drone does between "the tree asks" and "PX4 moves". |
| `as2_a8_tracker` | `tracker/src/hybrid_tracker.py` (YOLO26n + NanoTrack on Hailo), `tracker/src/as2_link.py` (mission link UDP 9091, `MissionRecorder`), `as2_a8_tracker/bridge_node.py`, `sim_vision*.py` | Camera → person tracks → `vision/target`, `gimbal/state`; takes `vision/command` (release, suppress, resume, set_attitude, **record**). |
| `as2_rescue_avoidance` | `brain.py`, `orca.py`, `coordinate.py`, `sim.py`, `train.py`, `evaluate.py` | Drone-to-drone avoidance (rules + learned brain), trained on the laptop. |
| `as2_rescue_perception` | `camera_node.py`, `detector_node.py`, `model_adapter.py` | Older RTSP/NCNN path (kept). |

Main ROS topics (per drone namespace): `rescue/command` (BT → runtime), `rescue/state`, `rescue/result`,
`vision/target|frame|command`, `gimbal/state`, `perception/tracks`, `motion_reference/pose|twist`,
`swarm/*`, `fc_guardian/state|request`, `payload/actuate`, `avoidance/enabled`.

### Run the tests

```bash
source /opt/ros/humble/setup.bash && source ~/aerostack2/install/setup.bash && source ~/aerostack2/rescue_ws/install/setup.bash
cd ~/aerostack2/aerixis/mission_planning/as2_rescue_planner && PYTHONNOUSERSITE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=$PWD:$PYTHONPATH:/usr/lib/python3/dist-packages python3 -m pytest -q test
```

The same command in `as2_rescue_runtime`, `as2_mission_manager`; GCS: `cd ~/aerixis_gcs && python3 -m pytest -q tests`.
Build the rescue workspace with `PYTHONNOUSERSITE=1 colcon build --base-paths src` inside `rescue_ws`.

## 5. Behaviour trees

Every mission tree has the same mandatory shell (`trees.vision_mission`, `features.custom_mission`):

```
RecoverThenFail
├─ Sequence
│   ├─ wait VehicleHealthy
│   └─ SafetyGate(VehicleHealthy)
│       └─ Offboard → Arm → ManagedTakeoff → [wait PeersFresh in a fleet]
│          → SetGimbalSearch → wait VisionHealthy → SetSearchArea
│          → <mission body> → ReturnToLaunch / ManagedLand → Disarm
└─ recovery: Fallback[ ReturnToLaunch → ManagedLand , RequestRecovery ]
```

| Mission | Body | Needs a KML? |
|---|---|---|
| 1 Track & target (`human_track_rtl`) | lanes, then `TrackTarget` the first person (hold, or **keep `distance_m`**, **`record` video**) | no: "Around the drones" holds a station (`ScanArea`) instead of lanes |
| 2 Orbit person (`human_orbit`) | `ScanArea` station watch → `OrbitTarget` the first person | no: "Around the drones" |
| 3 Geotag & resume | lanes; per person `ApproachOverhead` → `GeotagOverhead` → `ReleaseTargetLock` → `ResumeCoverage` | yes |
| 4 Geotag + drop | mission 3 + `DropPayload` once | yes |
| 5 Swarm coverage | lanes only (`SurveyWaypoint`) | yes |
| 6 Search & orbit | custom: lanes, geotag; chosen drones also orbit | yes |
| 7 Search, geotag & deliver | search drones as 3; delivery drones `AcquireTarget` → `FlyToTarget` → `DropAtTarget` | yes |
| 8 My drones, my tasks | per-drone feature specs | yes |
| custom | `features.py` from the mission builder | track/watch: optional |

Node reference: `docs/BT_NODE_GUIDE.md` (every registered node and port), `docs/BT_INVENTORY_AND_GRAPHS.md`
(graphs), `docs/ONBOARD_MISSIONS.md` (what each mission does in the air).
Ports appear in the XML only when used, so trees stay valid on drones running older software (the
validator rejects unknown ports).

## 6. Ground station (`~/aerixis_gcs`)

| File | Role |
|---|---|
| `server.py` | HTTP server + MAVLink link. Endpoints: `/api/state`, `/api/fleet`, `/api/fleet/command`, `/api/plan/kml`, `/api/emergency` (RTL/LAND/DISARM via FC guardian), `/api/mode`, **`/api/arm`** (Arm all / Disarm all), `/api/safety`, `/api/avoidance`, `/api/llm/status|start|chat`, `/api/sim/*`, `/api/archive`, `/api/missions` |
| `components.py` | Optional parts (Copilot, light / 3D simulator): installed + switched on = active; `/api/features`, `/api/components`; settings folder `AERIXIS_CONFIG_DIR` |
| `installer/aerixis-setup.sh`, `tools/build_release.sh` | Linux installer (install / add / remove / uninstall) and the public download builder |
| `fleet.py` | Drone list (`config/fleet.json`, `fleet_sim.json`), status polling and commands over the radio (`radio_rpc.py`, `radio_codec.py`) |
| `planner_bridge.py` + `vendor/as2_rescue_planner` | The same planner the drones use |
| `llm_planner.py` | Copilot: starts llama-server (GPU, partly GPU, or CPU when the simulator holds the GPU), prompt `RULES`, answer schema, checks (`check_plan`, `check_actions`, `apply_intent`, `complete_chain`) |
| `sim_control.py`, `simulation/` | PX4 SITL rescue arena: engine `sih` (light, PX4 built-in physics, no GPU) or `gazebo` (3D + cameras) |
| `mission_store.py`, `mission_archive.py`, `bt_execution.py`, `onboard_discovery.py` | Saved custom missions, flight archive, local BT runs, onboard panel discovery |

Web UI (`web/ui/js`):

| Module | Page / role |
|---|---|
| `main.js` | Shell, navigation, step guard, polling loop |
| `page-connect.js`, `simarena.js`, `simoverlay.js` | 1 Connect (radio, drones, simulation) |
| `page-readiness.js`, `preflight.js`, `dronecard.js` | 2 Swarm start (checks per link) |
| `page-plan.js`, `areadraw.js`, `mapview.js`, `missions.js`, `builder.js`, `tree.js` | 3 Plan (missions, KML / drawn / around the drones, parameters) |
| `page-upload.js` | 4 Upload & start |
| `page-live.js`, `links.js`, `emergency.js`, `missiondone.js` | 5 Operations |
| `page-logs.js`, `btlog.js` | 6 Logs & data |
| `page-diagnosis.js` | Diagnosis: every problem in plain words, the fix and the technical detail |
| `flightctl.js` | Menu flight controls: AI, mode, RTL, Land, Safety, **Arm all / Disarm all** (+ "did not arm" pop-up), Disarm |
| `aiplanner.js`, `copilot-actions.js` | Copilot chat panel and the GCS steps it can run |
| `core.js`, `alerts.js`, `appearance.js`, `autoreconcile.js`, `onboardcal.js` | Helpers, toasts, themes, ground reconcile, onboard panel |

Styles: `gcs.css` (base), `hallmark.css` (look), `layout-next.css` (tabbed layout `/next.html`),
`copilot.css` (chat panel, Arm report, Diagnosis).

## 7. Where to change what

| I want to… | Change |
|---|---|
| add a mission parameter | `trees.py` `VISION_DEFAULTS` + the node port in `rescue_nodes.hpp` + `mission.py` `VISION_OPTIONS` + `page-plan.js` `O` + sync the vendored planner |
| change how a drone tracks / orbits / geotags | `as2_rescue_runtime/vision_ops.py` (tests: `test/test_vision_ops.py`) |
| add a GCS page | new `web/ui/js/page-*.js` exporting `page`, add it to `PAGES` in `main.js` |
| teach the Copilot a new action | `llm_planner.py` `ACTIONS` + `RULES`, `copilot-actions.js` `RUN` |
| change what counts as "ready to fly" | `web/ui/js/preflight.js` |
| ship to the drone | rebuild the Pi image (`RASPI5_DEPLOYMENT_PACKAGE`), see `docs/RASPI5_ONBOARD_GUIDE.md` |
