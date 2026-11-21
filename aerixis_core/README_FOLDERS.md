# AERIXIS core — where everything is

The software that runs on each drone (and in the simulator), in simple words. Folder names say
what the code does; the ROS package, node, topic and service names inside did not change, so the
drones, saved missions and behaviour trees all still work.

```
aerostack2/
├── aerixis/                    AERIXIS's own features
│   ├── drone_link/             Talks to the ground station over the radio (MAVLink gateway)
│   ├── flight_controller/      Talks to the PX4 flight controller (Pixhawk bridge, PX4 messages, config)
│   ├── mission_planning/       Turns a KML area (or "around the drones") into one mission tree per drone
│   ├── mission_manager/        On the drone: receives, checks, starts and stops a mission tree
│   ├── rescue_actions/         What the drone does: survey, find, track, orbit, geotag, drop, return
│   │                           (+ the rate gate that keeps the Pi's CPU free)
│   ├── camera_tracking/        A8 camera: person detection + tracking on the AI HAT, gimbal
│   ├── collision_avoidance/    Keeps drones apart (rules + learned "brain")
│   └── onboard_tools/          Scripts on the drone: onboard service, control panel, Pi launcher,
│                               simulator helpers, field tools
├── framework/                  AeroStack2 itself (the drone framework AERIXIS is built on)
├── launch/                     START and STOP everything: launch/sim.sh, gcs.sh, onboard.sh,
│                               1_launch_gcs.sh, 2_launch_as2.sh, 3_launch_simulation.sh, start_field.sh, ...
├── docker/                     The Raspberry Pi 5 image (stays here: the Pi uses this path)
├── deploy/                     Older install packages and system services
├── tests/                      Test missions (KML) and integration tests
├── tools/                      Plan a fleet from KML, check the stack, rebuild the BT catalog
├── docs/                       Documents (CODE_MAP.md = how it all fits together)
├── legacy/                     Old files you chose to keep; not used
├── rescue_ws/                  BUILD ONLY for the rescue packages (src/ = links to aerixis/)
└── build/ install/ log/        BUILD ONLY for framework + drone_link + flight_controller
```

Build:

```bash
cd ~/aerostack2 && tools/build_core.sh            # both workspaces
cd ~/aerostack2 && tools/build_core.sh rescue     # only the rescue packages (fast)
```

The ground station is in `~/aerixis_gcs` — see its `README.md`.

The full guide (architecture, every folder, debugging): `docs/AERIXIS_CORE_GUIDE.pdf` (rebuild: `python3 docs/guide_src/build_guide.py`).
