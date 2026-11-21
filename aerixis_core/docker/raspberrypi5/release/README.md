# AERIXIS onboard software for the Raspberry Pi 5

This folder is one complete release: the ready-made onboard image and everything to run it.
Nothing is compiled on the Pi.

## Put it on a drone (about 10 minutes)

**1. Copy this whole folder to the Pi.** From the laptop, over the network:

```bash
./copy_to_pi.sh <user>@<pi-address>
```

Or copy the folder with a USB stick.

**2. On the Pi, install and start it:**

```bash
cd ~/AERIXIS_onboard_release/v*/ && ./install.sh
```

The installer checks the Pi, loads the image, keeps the previous version for rollback, keeps your
settings (drone ID, pairing token, staged missions) and shows every link at the end.

**3. Open the control panel** from a laptop or phone on the drone's network:
`http://<pi-address>:8090` (the installer prints the address).

## Everyday commands (on the Pi, in this folder)

| Command | What it does |
|---|---|
| `./aerixis status` | state of every link: flight controller, radio, camera, mesh |
| `./aerixis logs` | live output |
| `./aerixis token` | drone ID, system ID and pairing token for the ground station |
| `./aerixis vision` | where person detection runs (`./aerixis vision hat` puts it on the AI HAT) |
| `./aerixis restart` | restart everything (drone on the ground, disarmed) |
| `./aerixis rollback` | go back to the version that ran before |
| `./aerixis help` | the full list |

The software starts by itself after every reboot.

## The Hailo AI HAT

With the HAT fitted and its driver loaded, person detection (YOLO26n) and NanoTrack both run on the
HAT automatically. `./aerixis vision` shows it: `"detector_on_hat": true`.

- No `/dev/hailo0` on the Pi? Install the HAT driver once: `sudo bash install_hailo_pi.sh` (15 to 25 minutes).
- A model was chosen by hand on the panel earlier and vision is still on the CPU: `./aerixis vision hat`,
  then `./aerixis restart`.
- The tracker runs once per camera frame, so its rate is the camera's frame rate. The panel
  (Camera & AI) and the tracker video show the measured rate.

## Before the first flight with a new release

Props off, on the bench:

1. `./aerixis status`: every link you use is up; no undervoltage line.
2. Panel: flight controller shows mode, GNSS and no faults.
3. Ground station: the drone card turns green; run Arm all, then Disarm all.
4. `./aerixis vision`: detection on the HAT; walk in front of the camera, the gimbal follows.
5. Only then: a tethered hover, then a small mission.

## What is in this folder

| File | What |
|---|---|
| `aerixis-onboard-pi5-v<version>.tar.gz` | the onboard image (Docker, 64-bit ARM) |
| `install.sh` | install or update on the Pi |
| `aerixis` | everyday commands |
| `copy_to_pi.sh` | copy this folder from the laptop to a Pi |
| `compose.yaml`, `onboard.env.example` | how the container runs; the drone's identity |
| `install_hailo_pi.sh` | AI HAT driver and firmware for the Pi (host side) |
| `RELEASE_NOTES.md` | what changed, what was tested, what was not |
| `VERSION`, `BUILT_ON` | version and build details |
