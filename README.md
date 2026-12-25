# AERIXIS — automation software for drones (plug and play)

Flood-rescue / search drone software: autonomous survey missions planned from a KML area, person
detection and gimbal tracking with an A8 camera, geotagging, payload drop, multi-drone (swarm)
coverage with collision avoidance, an emergency FC guardian, and a ground control station.

Built on Aerostack2 (ROS 2 Humble) and PX4 v1.16 (uXRCE-DDS). Onboard computer: Raspberry Pi 5
(Docker image). Ground station: AERIXIS Mission Control on a Linux or Windows laptop.

## Install (no building needed)

Download from the [Releases](../../releases) page:

| File | For | What it installs |
|---|---|---|
| `aerixis-gcs_<version>_all.deb` | Ubuntu 22.04 / 24.04 laptop | AERIXIS Mission Control with all its dependencies. Optional parts from the setup wizard: AI Copilot, light simulator, 3D simulator |
| `AERIXIS-Mission-Control-Setup-<version>.exe` | Windows 10 / 11 | AERIXIS Mission Control with its own Python and every library; optional AI Copilot |
| `aerixis-gcs-<version>-linux.tar.gz` | any Linux | the same ground station as the .deb, installed by `./install.sh` |

Linux: `sudo apt install ./aerixis-gcs_<version>_all.deb`, then open **AERIXIS Mission Control**
from the menu. The first start opens **AERIXIS Setup**.

### Updates

AERIXIS Mission Control looks here for a new version when it is online and shows it on its **Updates**
page: what is new, and whether it is a stable or a test version. One button downloads it, checks its
signature and installs it; settings and missions stay. It never installs while a drone is flying.

- **Stable** versions are offered to everybody.
- **Test** versions are built from every change to `aerixis_gcs/` (tests, the installers, and a run on a
  real Windows). They are offered only to people who switch test versions on in the Updates page.

Versions 1.0 to 1.4 cannot update themselves: install a newer one over them once.

Simulator on Linux (Ubuntu 22.04 only): `aerixis-setup add sim_light --build` downloads and builds
everything it needs: ROS 2 Humble (apt), this repository's AERIXIS core (git), PX4 v1.16.1 from github.com/PX4 with the AERIXIS patch,
and the Micro XRCE-DDS agent. It takes 1-2 hours and about 15 GB. `sim_3d` adds Gazebo Harmonic.

Windows: run the `.exe`. The simulators need Linux (on Windows: WSL2 with Ubuntu 22.04, then the
Linux steps inside it).

Raspberry Pi 5: the onboard software is not on the Releases page yet. How to build and install its Docker image:
[aerixis_core/docker/raspberrypi5/README.md](aerixis_core/docker/raspberrypi5/README.md).

## What is in this repository

| Folder | What it is |
|---|---|
| `aerixis_core/` | **AERIXIS core**, the onboard software: Aerostack2 (modified) in `framework/`, the AERIXIS packages in `aerixis/` (flight controller bridge, mission manager, planner, rescue runtime, FC guardian, avoidance, A8 tracker + AI, drone link), launchers in `launch/`, the Raspberry Pi 5 Docker image (`docker/raspberrypi5/`) and docs (`docs/IMPLEMENTATION_STATUS.md` is the detailed engineering log) |
| `aerixis_gcs/` | **AERIXIS Mission Control**, the ground control station: Python backend, web UI (GUI 1 with the menu on the left, GUI 2 with the menu on top), drone link (MAVLink radio or Ethernet/UDP over SIYI), mission planner, installers (`installer/`, `tools/build_deb.sh`, `tools/build_windows.sh`) |
| `sitl/` | PX4 v1.16.1 SITL changes (`px4-v1.16.1-aerixis.patch`, `px4-rc.as2`) and the SITL runner `run_px4_sitl.sh` |

Not included on purpose: build outputs, logs, flight records, the Copilot model, real pairing
tokens (`aerixis_gcs/config/fleet.json`) and the onboard settings file with the panel PIN
(`onboard.env`). Create your own from the examples.

## Developer setup (Ubuntu 22.04, ROS 2 Humble)
```bash
git clone <this repo> ~/aerixis && cd ~/aerixis && ./setup.sh
```
`setup.sh` links `~/aerostack2` to `aerixis_core/` and `~/aerixis_gcs` to `aerixis_gcs/` (the
launchers expect those places). Then build the core (`cd ~/aerostack2 && tools/build_core.sh`) and
start the parts with `launch/gcs.sh start`, `launch/sim.sh start 1 --engine sih` and
`launch/onboard.sh`; see `aerixis_core/launch/README.md`.

Build the installers: `cd ~/aerixis_gcs && tools/release.sh` (needs `VERSION` raised first).

## Hardware this was built and tested with
Raspberry Pi 5 (16 GB), PX4 v1.16.1 flight controller over Ethernet (uXRCE-DDS, UDP 8888),
SIYI A8 mini camera, SIYI MK15 air unit + HM30 ground unit (telemetry and video over IP,
192.168.144.x), SiK telemetry radios (57600 baud) as the fallback link.
The Pi needs a stable 5.1 V / 5 A supply: undervoltage throttles the CPU and causes lag.

## Licences — read before any commercial use
- Aerostack2, PX4 / px4_msgs and this project's own packages: BSD-3-Clause. ROS 2, Fast DDS,
  OpenCV, ncnn: Apache-2.0 / BSD. OC-SORT and filterpy (vendored): MIT. pymavlink: LGPL-3.0.
- **The bundled detection models are Ultralytics YOLO models under AGPL-3.0**
  (see each `metadata.yaml`). Closed-source commercial use needs an Ultralytics Enterprise
  licence or models retrained on a permissively licensed detector.
- Not legal advice; check licences and your country's drone regulations before selling.

## Known limitations
- Field validation is ongoing; see `aerixis_core/docs/IMPLEMENTATION_STATUS.md`.
- The installers are not code-signed: Windows SmartScreen asks for "More info → Run anyway". Windows 11 computers with
  *Smart App Control* switched on block them completely: see the [installation guide](aerixis_gcs/installer/INSTALL.md).
- Some developer scripts still assume `~/aerostack2` and `~/aerixis_gcs`; `setup.sh` creates them.
