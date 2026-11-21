# AERIXIS onboard v1.1.4 — release notes

Built 14 November 2026 on the laptop for the Raspberry Pi 5 (64-bit ARM). The Pi currently runs
v1.1.1; v1.1.2 and v1.1.3 were built but never installed, so this release brings all three.

## What is new in v1.1.4

**Fixed**

1. **A survey could be refused in mid-flight at the edge of the search area.** Lanes ended exactly
   on the area edge; after rounding they were a fraction of a millimetre outside, and a drone that
   stopped a few centimetres past a lane end had its next leg refused ("Route refused: Requested
   transit crosses outside/excluded area"). The mission then ended in return-and-land. Lanes now
   stop 1 m inside the edge, and a lane cut by a hole or no-fly zone ends before it (it used to end
   up to 2 m inside). Found in the simulator on 13 November; two new tests.
2. **Vision no longer depends on a manual choice to use the Hailo AI HAT.** With a HAT fitted, its
   driver loaded and no model chosen by hand, person detection (YOLO26n) starts on the HAT; NanoTrack
   follows by itself. A stored choice on the panel still wins.
3. **A HAT that does not answer can no longer leave the drone without detection.** If a HAT model is
   active but the HAT cannot be opened (not fitted, driver not loaded, or driver, firmware and HailoRT
   versions differ), the tracker starts on the CPU model and says why.
4. **Saving the onboard-computer choice on the panel no longer pins the CPU model** on a Pi that gets
   a HAT later.
5. **The image no longer carries test files and evaluation results** (the build's ignore list still
   had the folder names from before the reorganisation).

**New**

- `vision` command: `./aerixis vision` shows where detection and NanoTrack run; `./aerixis vision hat`,
  `cpu` or `auto` switches.
- Release folder with `install.sh` (loads the image, keeps settings and the previous image), the
  `aerixis` everyday command, and rollback.
- From 12 November, new on the drone with this image: missions without a KML ("around the drones":
  orbit or track the first person), track at a kept distance with video recording, arm and disarm
  from the ground station without freezing telemetry, a new mission after PX4 stayed in Offboard
  while disarmed.

## Carried over (first time on the Pi)

- **v1.1.2:** the Pi no longer disturbs manual flight (no setpoints unless AERIXIS owns Offboard);
  the flight controller's USB port can carry the PX4 link.
- **v1.1.3:** a landing that runs past its time limit is handed to PX4 LAND instead of being cancelled
  into a low hover; 2.5 m separation between drones; avoidance passes on the shorter side and waits at
  a shared point; all vision networks compiled for the HAT.

## What was tested

| Check | Result |
|---|---|
| Automated tests on the laptop | planner 92, mission manager 20, rescue runtime 253 (+ 1 known LoRa mesh test failing as before), avoidance 30, gateway 25, tracker bridge 15, tracker 101 |
| Static check of all onboard Python (pyflakes) | no undefined names |
| Simulator (PX4 SIH, one drone), from the ground station | plan, upload, validate onboard, start, fly, return and land |
| Image built natively on the Raspberry Pi 5 (62 min) and checked there | passed: 11 onboard packages, tree runner (118 node types), XRCE-DDS agent, lane-edge fix, HailoRT 4.24.0 and the tracker's Python (OpenCV 4.10, numpy 1.26, ncnn), YOLO26n and NanoTrack HEF files, onboard service, no test files |
| New image with the real AI HAT passed in (read-only) | HAT answers (Hailo-8L, firmware 4.24.0); detection starts on your YOLO26n on the HAT by itself |

## What was NOT tested: do these on the bench, props off

- **Nothing in this release has run on a Raspberry Pi or a real aircraft.** It was built and checked
  on the laptop only.
- **Tracking a person on the HAT with the camera has not run yet.** The image opens the HAT and
  chooses the YOLO26n model; detection and NanoTrack were checked against the float models in
  Hailo's emulator. The A8 camera was not connected during the build.
- **Frame rate.** The tracker works once per camera frame, so its rate is the camera's frame rate
  (the A8 mini delivered 25 frames per second when measured on 25 October; its stream is labelled
  30). With detection and NanoTrack on the HAT the Pi should keep up with the camera; measure it on
  the panel (Camera & AI) before relying on it.
- **Arming and Offboard on the real flight controller.** The flight controller runs PX4 1.16.x,
  the same version as this image's PX4 message definitions (px4_msgs, release/1.16), so the
  messages match. Arming and Offboard through this image have still only been tried in the simulator.
- **More than one real drone**, and the mesh radios.

## Measured on the Pi after installing (AI HAT, no camera)

YOLO26n detection 23.7 ms per frame including its CPU work; NanoTrack's follow step 12.2 ms (36-65 ms on the CPU
before); a tracked frame (follow every frame, detect every 4th) 12.7 ms, so the HAT side is not the limit for 30 fps.
The camera's own frame rate and video decoding are measured only with the camera connected.

## Known open problems

- In the simulator, after a simulator restart, the drone wandered 3 to 4 m off its lanes and the
  mission ended in return-and-land ("Aircraft left the approved leg corridor", limit 3 m). The same
  lanes stayed within 0.9 m earlier that day. Not explained yet. On the first tethered hover and
  the first lane flight, watch how well the drone holds position.
- The flight controller itself is not flight-ready (bug audit of 11 November, section A: motor
  outputs, power module and other parameters were reset by firmware flashes).

## Going back

`./aerixis rollback` on the Pi returns to the image that ran before this install; running it again
returns to this one. Settings and the pairing token are not touched by either.
