# Implementation status — 2026-10-24

What is built, what is verified, and what is still open. This file is written to be
accurate rather than optimistic: SITL success is not flight qualification.


## 2026-11-17 (23:10): real Pi + simulated FC mission test; flight priority + 50 Hz odometry

- Method ("option B"): PX4 1.16 SIH SITL on the laptop, uxrce client restarted with -h 192.168.1.50 -p 8889
  (over the switch; over the hotspot Wi-Fi RTT was 1-2 s = invalid). Pi pi_launcher.json fc_mode udp /
  fc_udp_port 8889 (backup pi_launcher.json.before_sitl_20261117-171354) so the real FC (8888) is ignored.
  Mission: `mission_cli.py run --kml sample_field_mission.kml --template survey --altitude 12 --spacing 15
  --speed 2` inside the container (KML must be copied into the container after every recreate). Recorder
  ~/pi_cpu_rec.sh + rec_analyse.py on the Pi.
- Laptop enp7s0 still 192.168.1.10 (= FC address!): netplan change script never ran; while plugged into the
  switch the Pi's ARP maps 192.168.1.10 to the laptop. Unplug the laptop before using the real FC.
- **Fixes (image pi5-v1.1.7-quick9 1d73d4339064):** as2_onboard_service LINK_NICE: fc/guardian/as2 -10,
  manager -5 (AERIXIS_FLIGHT_NICE), so flight > detector (-7) > tracker (-2); Pixhawk platform
  `odom_rate_hz` (default 50, 0 = every PX4 message) rate-limits odometry into AS2 (pose/tf measured ~40 Hz
  with SITL's uneven odometry).
- **Result, same mission:** baseline SUCCESS, load median 15.2 / max 16.7, 3.72 cores, tracker 18.6 fps;
  fixed SUCCESS, load 7.8 / 9.2, 3.10 cores, tracker 21.1 fps. Remaining big users: tracker ~0.8,
  rescue_runtime 46 %, mavlink_gateway 24 %, platform 19 %.
- Not yet: real-FC bench checks with the new image, clean full v1.1.7 build, geotagging (needs intrinsic +
  extrinsic calibration and a ground-height source).
- 23:20: SITL stopped, pi_launcher.json restored (fc_mode both, 8888), laptop unplugged from the switch; Pi
  ARP 192.168.1.10 -> FC d2:02:98:xx:xx:xx again; real FC data back on quick9 (formats matched, odom 50 Hz,
  battery 24.4 V 67 %, disarmed).

## 2026-11-17 (22:30): panel video black in some browsers; lock losses = Pi CPU overload

- **Black camera box** (GCS Onboard calibration page and the Claude app browser pane): the panel (:8090)
  framed the tracker page on :8080; that browser does not load another origin's frame/image (even an
  <img> from :8080 stayed 0x0), while :8080 opened directly works. Fix: panel relays the MJPEG itself at
  `/camera/` + `/camera/stream.mjpg` (same origin), camFrames uses it; server.daemon_threads = True.
  Verified: relay 55 frames/4 s on the Pi; in the pane the framed image is 640x464. Image pi5-v1.1.7-quick8.
- **Lock losses now = CPU overload:** load average 12 on 4 cores, flight software 2.4 cores (60 %), free
  0.41. Last 4 min: 12 "detector confirmation expired", 7 "OC-SORT identity changed", 7 releases.
  Consumers: tracker 70+31+9 %, rescue_runtime 40 %, mavlink_gateway 31 % (busy since the GCS link
  connected), platform 20 %, ~15 nodes 7-11 % each. /tf 102 Hz x 8 subscribers, twist 100 Hz x 7, pose
  100 Hz: AS2 C++ nodes (controller_manager, TakeOff/GoTo/FollowPath/Land behaviours, platform, state
  estimator); rescue Python nodes are already rate-gated. Proposed (not done): odometry 100 -> 50 Hz into
  AS2 in the Pixhawk platform (setting), check the gateway's 31 %, SITL test before the Pi.

## 2026-11-17 (22:00): gimbal bearing Kalman filter + A8 attitude feed fixed

- Gimbal smoothing before: NO EKF. A8 stabilises itself (SIYI firmware, own IMU loop; we send 0x07
  speed only). AERIXIS loop (hybrid_tracker UnifiedGimbalController, 50 Hz): aim-ahead from image-plane
  speed (EMA 0.5, lead 0.2 s "max"), deadband 0.035, P on |e|^1.15 (kp 40/32, kd 0), EMA output alpha
  0.25..0.65, cap 100. OC-SORT has a linear KF (box, identity only).
- **New `tracker/src/bearing_kalman.py`:** per axis bearing = picture angle + k * A8 angle at the frame time,
  constant-velocity KF (sigma_a 60 deg/s2, meas 0.7 deg, 5-sigma restart); the 50 Hz loop uses the
  predicted offset at now + lead (existing deadband/gains/smoothing unchanged). k learned from the gimbal's
  response to our commands (command sign vs measured rate, >= 15 samples, >= 75 % agreement) — NOT from
  bearing smoothness (both signs are smooth while the gimbal follows). Falls back to the old aim until
  learned or when attitude > 0.3 s old. A8_BEARING_KALMAN=0 disables. Status line shows aim:KF/IMG.
- **A8 attitude feed was broken while the gimbal moved:** the A8 answers to the UDP port of the LATEST
  packet; the reader had its own port, the controller sends 0x07 at ~46/s from another -> 0x0D answers
  went to the controller's (unread, 213 KB queued) socket; gimbal/state fresh only 20/49, ages to 1.6 s.
  Fix: AttitudeReader(sock=controller socket, start=False), started after the start-up centre check
  (which reads that socket). After: 71 fresh in 10 s, age median 47 ms, max 138 ms; reported rate sign
  = angle-change sign (84/85). Learned live: yaw k = -1 (an earlier +1 came from the broken feed).
  0x25 attitude stream: no answer from this A8 (fw), not used.
- Tests: tracker 126 pass (bearing 9, attitude socket 2 with a fake A8 that answers the latest sender).
- Pi runs pi5 = pi5-v1.1.7-quick6 60e0ab8652a5 (quick5 = quick4 + as2_link/hybrid_tracker socket fix;
  quick4 = quick3 + Kalman), pi5-prev = v1.1.6.
- **Live 2 min with the fixed feed (22:07-22:09):** KF steered 73/73 locked samples (before the feed fix
  7/67), gimbal/state fresh 39/39, signs yaw -1 pitch -1 learned in seconds, LOCKED 24.3 fps, 5 lock losses,
  4 identity in doubt (user walking across to the edges).
- **Stream picture:** the HUD banner was drawn OVER the top 104 px (29 %) of the 640x360 picture -> the
  stream showed a 640x256 strip (looked like a wrong aspect). Now `HUD_BANNER_H` panel stacked ABOVE: stream
  640x464 = panel + full 16:9 picture (A8 main stream 1280x720 scaled to 640x360); red lock box offset;
  debug VideoWriter sized (fw, fh+104). Test tests/test_hud_layout.py. Verified on a live stream frame.
  Pi: pi5 = pi5-v1.1.7-quick7. Source only (next build): "⚡ LATENCY" -> "LATENCY" (OpenCV drew "???").
- Tracker tests 128 pass.

## 2026-11-17 (20:30): after a Pi reboot — HAT unused (new device number) + FC address lost; both fixed

- **HAT:** hailo_pci came up as char major **240** (was 510). The container only allows `c ${HAILO_MAJOR}`
  from .env (510) -> HAT "does not answer" -> detection on CPU 198 ms, NanoTrack CPU 70 ms, CPU 93 % ->
  big camera latency. Cause: at boot Docker restarts the container by itself; only `./aerixis start` re-reads
  the major. Fixed: `./aerixis restart` (.env HAILO_MAJOR=240, container recreated, CPU-bar panel fix
  re-copied) + boot check `~/aerixis_boot.sh` via user pi crontab `@reboot` (runs ./aerixis start from the
  compose working_dir label; log ~/aerixis_boot.log). PCIe Gen3 x1 8 GT/s OK.
- **FC address:** 192.168.1.50 made permanent in /etc/netplan/60-aerixis-camera.yaml (backup
  .before_fc_eth_20261117; netplan generate OK; added live). FC data back (70 topics, 25.65 V); format checks
  switched "(after the fallback)" = late-FC fix worked live.
- **Remaining camera lag = tracker lock logic under HAT contention:** with a lock, detector + NanoTrack share
  the HAT (npu 63-92 %), Track 46-58 ms, YOLO 40-100 ms, 15-20 fps; lock flips LOCKED/COAST: of the last 200
  changes 45 x "OC-SORT identity changed; waiting for three matching detections" (IDs up to 130), 23 x
  COAST "Nano 0.96; detector age 0.30 s", 21 x ambiguous candidate. Proposed (not done): trust Nano >= 0.9
  up to ~1 s detector age, detector rate limit while LOCKED (~5 Hz), faster re-attach of new IDs.
- Tracker code is byte-identical v1.1.5 -> running image (md5 of hybrid_tracker/dual_tracking/detector_models/
  nano_hailo/as2_link): no regression from v1.1.6/7. What changed since the 14 Nov lock test: FC now
  connected (+~1.3 cores flight software) and HAT shared detector+NanoTrack (already 90-100 % on 14 Nov).
- **Done 2026-11-17 ~20:55 (tracker):** `DualTracker.wants_detection()` + hybrid_tracker submits to the
  detector at most `A8_LOCKED_DETECT_HZ` (default 10; 0 = off) while LOCKED with Nano >= 0.8, no identity
  work and not at the edge; full speed otherwise. Lone reborn ID (only detection of our class, id >
  known_max_id) re-attaches at overlap >= 0.3 (0.5 next to others); old IDs still need 3. Log line
  "Re-attach waits for 3 detections: ..." with the numbers. Tests: tracker 115 pass (5 new).
- Pi now runs pi5 = pi5-v1.1.7-quick3 18b926ae4830 (quick2 + tracker files + onboard_web CPU-bar fix,
  docker commit), pi5-prev = v1.1.6. Log: "Detector while locked: 10 Hz", HAT in use.
- **Live test 2 min (user walking, 21:00-21:02 IST):** LOCKED 25.4 fps avg (before ~15-20), HAT 53-72 %
  (before 89-92 %), NanoTrack 37 ms avg (16-65; before 46-58), detector 42-46 ms. Lock: 0 "identity in doubt"
  (before 65 in 13 min), 3 lock losses (before 40 in 13 min), 9 "target left the frame" (edges). Re-attach
  waits seen: old ID (id <= known_max, overlap 0.40) and id == known_max with overlap 0.10-0.16. Further
  option: A8_LOCKED_DETECT_HZ=5 (frees more HAT time for NanoTrack).
- **5 Hz test (A8_LOCKED_DETECT_HZ=5 in onboard.env, backup onboard.env.before_5hz_20261117; 21:06-21:08):**
  LOCKED 27.7 fps, NanoTrack 29.7 ms, HAT 50-61 % (a bit better than 10 Hz) BUT lock worse: 7 losses
  (10 Hz: 3), 12 "target not seen", COAST 27 (12), identity changed 13 (5), re-attach waits 11 (5): sparser
  detections -> more OC-SORT ID churn. Recommendation: back to 10 Hz (default).

## 2026-11-17 (00:15): FC over Ethernet to the Pi through a switch; v1.1.7 (late-FC fix + network panel)

- Aeromind6X on the Pi via a switch: no FC data because the Pi's FC link was `fc_mode serial` (agent only
  on /dev/ttyAMA0). Network was fine (FC 192.168.1.10 0.3 ms, A8 192.168.144.25 reachable, Pi has
  192.168.1.50 only from the manual `ip addr add`, NOT permanent). Set fc_mode `both` in
  /data/.config/as2/pi_launcher.json (backup .before_eth_20261116-184154) + `./aerixis restart`: 70 /fmu
  topics, status, battery 25.39 V; format checks chose the new px4_msgs layouts.
- v1.1.7 = late-FC fix (FormatProbe / platform GPS keep asking every 5 s after the 20 s fallback and switch
  on a late answer; tests: unit test with a fake FC + platform live with a fake FC online after 25 s) +
  onboard panel network section (`aerixis/onboard_tools/fc_network.py`, GET /api/fc_net: Pi interfaces,
  FCs on Ethernet with MAVLink sysid and DDS target, ✓/✗ whether the Pi owns it; tests/rescue/
  test_fc_network.py) + fc_mode default `both` shown as "Auto (Ethernet + UART)".
- Quick image (2.5 min, platform recompiled inside v1.1.6 + px4_compat.py replaced, docker commit):
  as2-rescue-onboard:pi5-v1.1.7-quick eec587b02066 (without the panel feature). Full Dockerfile build
  restarted 00:15:38 with everything (the first one, started 00:11, was stopped by PID to include the
  panel); compare both when done.
- **Running on the Pi since 2026-11-17 ~00:20 (user: "recompile my 1.1.6 now with all fixes"):**
  as2-rescue-onboard:pi5 = pi5-v1.1.7-quick2 bc3a5a19928f = quick image + onboard_tools fc_network.py /
  onboard_web.py / onboard_links.py copied in (docker commit). pi5-prev = v1.1.6 (a9900b5a0132). Checked
  (image check script, platform binary has the keep-asking code), drone disarmed before the switch,
  recreated with `docker compose up -d --force-recreate onboard` in ~/AERIXIS_onboard_release/v1.1.6.
  After start: version 1.1.7, all links running (gcs "PX4 uXRCE-DDS connected", camera up through the
  switch), GPS/failsafe formats = new px4_msgs, /api/fc_net: FC 192.168.1.10 sys 1 DDS -> 192.168.1.50 ✓,
  panel shows "Auto (Ethernet + UART)". To be replaced by the full v1.1.7 build when it is checked.
- Camera lag 00:35: NOT heat (Pi 47-49 °C, 2.4 GHz, not throttled) but CPU starvation by the full v1.1.7
  build on the same Pi (load 22-26, 99 % busy, 0 % idle): tracker 10-18 fps (needs 19), tracker got 0.42
  cores, NanoTrack on HAT 45 ms. Underlying (also idle): detector back to back -> 18-25 fps; fix =
  detector rate limit while LOCKED (not done yet). Panel CPU bar drew "Other" in light grey like the empty
  track -> looked half free; now amber "Other programs (not AERIXIS)" + "⚠ slows the camera" + a Free
  line (onboard_web.py; hot-copied into the running container, web link restarted; the full build started
  00:15 does NOT contain it).
- 00:40 user: stop the full build (it added nothing the Pi lacked). Stopped by PID (BUILD_EXIT=130). After:
  CPU 54 % busy / 45 % idle, tracker 24.2 fps (was 10-18), detector 21 ms (was 39), Pi 44 °C.
  NEXT full build must include everything: v1.1.7 code + network panel + CPU-bar fix (+ detector rate
  limit if done), at a time the camera is not in use. The CPU-bar fix lives only in the running
  container until then (lost on container recreate).

## 2026-11-16 (late): Aeromind6X battery showed "-.-- V" in QGC — two drivers on battery 1

- Power module is digital: INA228 on I2C bus 1 (0x40), SENS_EN_INA228 1, INA228_SHUNT 0.0005, started by
  the board script as battery 1 (`ina228 -X -b 1 -t 1`). It reads correctly (25.90 V 6S, 0 com errors).
  FC rails fine (5 V 4.91, brick valid). Battery check passes; arming blocked only by position estimate
  (indoors), no RC (warning) and one "system" item (text only in QGC).
- PX4's analog `battery_status` driver ALSO publishes battery 1 (POWER1 analog pins, -0.17 V, not
  connected). PX4's MAVLink BATTERY_STATUS stream sends every instance, both as id 0 -> QGC alternated and
  showed "-.-- V". No parameter separates them (same BAT1_* and source).
- Fix (user plugged the FC SD card into the laptop): created `etc/extras.txt` on its FAT partition with
  `battery_status stop` (runs at the end of every PX4 boot). Undo: delete the file. Not yet verified on the
  FC (needs the card back in + reboot). The card is an old Raspberry Pi OS card: partition 1 (BOOTFS) =
  PX4's FAT, partition 2 = leftover Debian rootfs.
- Voltage "calibration": none for a digital module (QGC's voltage divider / amps per volt are analog only);
  current is scaled with INA228_SHUNT if a clamp meter disagrees. BAT1_V_CHARGED is 4.4 V (LiHV) — confirm.

## 2026-11-16 (night): one AERIXIS build for any PX4 firmware (message translation + format check)

User: keep the new FC firmware (PX4 main f31e1c4277) but do not drop the old messages; AERIXIS must adapt
to whatever firmware the FC runs. Done in source (laptop build + live test below; Pi image not rebuilt):

- **px4_msgs** = PX4 f31e1c4277 msg/ + msg/versioned/ + srv/ (as PX4 Tools/copy_to_ros_ws.sh); see
  `px4_msgs/PX4_SOURCE.txt`. Old set backed up: ~/AERIXIS_backups/code_backups/2026-11-16/px4_msgs_release1.16_392e831.tgz.
- **px4_msgs_old** (new package, PX4's): older versions of versioned messages (VehicleStatusV0,
  VehicleLocalPositionV0, BatteryStatusV0, ...) + AERIXIS additions **SensorGpsV116, FailsafeFlagsV116**
  (PX4 v1.16 layouts of two non-versioned messages). Its typesupport is renamed to px4_msgs::msg::X_ on
  the wire, so DDS matches the FC.
- **translation_node** (new package, PX4's): converts versioned topics between versions automatically
  (FC v1.16 vehicle_local_position <-> our vehicle_local_position_v1 ...); idle when versions match.
  Started next to the XRCE agent by onboard_links.cmd_fc (all fc_modes, killed with the link), by
  sitl_onboard.sh (one per /droneN namespace) and sitl_mission_test.sh. Pi image: Dockerfile copies both
  packages and builds them. Older launch/*.sh helper scripts do not start it.
- **Topic names from MESSAGE_VERSION** (px4_compat.topic / px4_compat::topicName<T>): fc_guardian,
  guardian.launch.py, fc_health_node, gateway (px4_status_topic is now a base name; it appends _v<N>),
  onboard_links, pixhawk platform battery. No hard-coded `_v1` left in AERIXIS code.
- **Non-versioned topics: PX4 format check.** `px4_compat.FormatProbe` / C++ `startGpsFormatCheck` send
  /fmu/in/message_format_request and compare PX4's FNV-1a field hash with ours (hash of the installed .msg
  file; verified equal to the real FC on 9 topics). Subscribe with the matching layout (newest, else
  PX4 v1.16); no match/no answer in 20 s -> fallback: platform GPS from vehicle_global_position,
  fc_health GPS from its MAVLink tap and no fault list, runtime without failsafe flags. fc/health JSON
  now has `px4_formats` (what was chosen per topic).
- **Kill switch fixed:** ownKillSwitch published /fmu/in/manual_control_switches, which no PX4 version
  bridges over uXRCE-DDS (never reached the FC). Now VehicleCommand ARM_DISARM param1 0, param2 21196
  (forced disarm).
- BatteryStatus v1 dropped `serial_number` (platform now sends an empty serial).
- Tests: as2_rescue_runtime/test/test_px4_compat.py (6, incl. hash values the real FC reported).
  Suites: runtime 260, gateway 25, mission manager 20, planner 92, platform control ownership 17, all pass.
  Run them on their own ROS_DOMAIN_ID while a real FC agent runs (the FC's live /fmu topics otherwise
  mix into the guardian node tests); gateway needs PYTHONNOUSERSITE=1; the platform test needs
  ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=211 AS2_PIXHAWK_TEST_EXECUTABLE=install/.../as2_platform_pixhawk_node.
- **Live, new FC (PX4 main) over laptop Ethernet:** hash of 9 topics = FC's; platform chose px4_msgs
  SensorGps in 1 s; battery_status_v1 and IMU arrive; fc_health chose px4_msgs SensorGps/FailsafeFlags,
  status + fault list decoded; 0 vehicle_command sent; translation node idle (versions match).
- **Live, PX4 v1.16.1 SIH SITL (/drone0, same agent):** translation node turns vehicle_local_position
  (v0, 98 Hz) into vehicle_local_position_v1 (98 Hz, valid data) and battery_status v0 -> v1 (16.2 V);
  vehicle_status is v1 on both. Platform chose "PX4 v1.16 SensorGps (px4_msgs_old)" (3edf4ec9), GPS 3D
  fix 10 sats; fc_health chose SensorGpsV116 + FailsafeFlagsV116. Same build, no setting changed.
- Gotcha: two PX4 clients on one agent need different UXRCE_DDS_KEY (SITL instance 0 = key 1 = the real
  FC: "timeout during time synchronization"); the SITL test ran as instance 3.
- **v1.1.6 built natively on the Pi** (10.150.64.84; 57 min first build, 14 min cached rebuild after a fix):
  image sha256:a9900b5a0132, release ~/AERIXIS_onboard_release/v1.1.6 (`latest`), checksum OK. Image
  check passed (15 packages, translation node at the path onboard_links uses, hashes = FC, HAT models,
  HailoRT 4.24.0, no tests) and the Ethernet FC-link command was run inside the image.
  Bug found by that check and fixed: cmd_fc serial/udp built `setup && ( translation ) &`, which put the
  setup in the background and started the agent without LD_LIBRARY_PATH -> `foreground()` helper.
  **Installed 2026-11-16 ~23:55** (user's sudo): pi5 = v1.1.6 (a9900b5a0132), pi5-prev = v1.1.5; drone0
  settings carried over; FC link = agent + translation_node running, no library errors; YOLO26n on the
  HAT. With no FC on the Pi, the format checks timed out (20 s) -> fallbacks (platform GPS from
  vehicle_global_position, no failsafe flags). WEAKNESS: the fallback is kept until restart even if
  the FC connects later -> should keep asking and switch on the answer (needs core rebuild).
  Still open: Pi Ethernet link to the FC (fc_mode udp, eth0
  192.168.1.50 permanent), laptop netplan still 192.168.1.10, nothing committed.

## 2026-11-16 (evening): new FC = Arkin Labs Aeromind6X; PX4 reflashed; first Ethernet contact with the Pi

- New FC: Arkin Labs **Aeromind6X** (STM32H743, board ID 1850, bootloader protocol 5, 1 966 080 B flash).
  USB: bootloader shows as `1209:5741 "Aeromind6X"`; PX4 shows as `3185:073a "Aeromind FMU v6X.x"`.
- On the Pi Ethernet (21:01) it ran PX4: IP **192.168.1.10**, MAVLink broadcast to 192.168.1.255:14550
  (sys 1, quad, disarmed), and ARPs for **192.168.1.50** (its companion/agent address). Link dropped at
  21:03:38 (power/plug). The Pi got 192.168.1.50/24 on eth0 by hand (not persistent; the netplan file
  60-aerixis-camera.yaml has 192.168.144.20 + 192.168.10.20 only). AERIXIS still has fc_mode serial
  (pi_launcher.json) -> must become udp (agent udp4 8888) for Ethernet.
- Afterwards on the laptop the FC stayed in its bootloader (no PX4 start after a clean replug). Flashed
  Arkin's `arkin_aeromind6x_default_v1.16.1.px4` (~/Downloads/v16.1_PX4-Aeromind_6x-.../) with PX4
  v1.16.1 `Tools/px_uploader.py` on the user's OK: erase/program/verify OK in 15.6 s, PX4 starts, QGC
  opens it. Parameters not yet checked after the flash.
- 21:44: on the user's request flashed `~/Downloads/arkin_aeromind6x_default.px4` (downloaded 21:40; board
  1850, "Arkin Aeromind6X", commit f31e1c4277, built 2026-09-25, reports version v0.0.0 = untagged).
  PX4 boots, full MAVLink on USB (sys 1, disarmed). Its parameter set is PX4 **1.17-era / main**, not
  1.16.2 (new: UXRCE_DDS_NS_IDX, UXRCE_DDS_FLCTRL, EKF2_GPS_MODE, SENS_BAR_AUTOCAL, MAV_S_MODE; many
  FW_LND_* / FW_T_* removed). AERIXIS v1.1.5 is built against px4_msgs release/1.16 -> DDS topics may not
  match; either reflash Arkin v1.16.1 or rebuild the image with matching px4_msgs.
- User chose to KEEP it. Commit f31e1c4277 = upstream PX4 main 2026-02-03 ("boards: Add board support for
  Arkin Labs A2M6X board"), 439 commits past v1.17.0 (1.18-dev). FC params kept after the flash
  (SYS_AUTOSTART 4001); UXRCE_DDS_CFG 1000, AG_IP 192.168.1.50, PRT 8888, DOM_ID 0, MAV_2_CONFIG 1000.
- **Laptop <-> FC XRCE-DDS over Ethernet works (21:52):** laptop enp7s0 had 192.168.1.10 from netplan
  (same as the FC!) -> moved to 192.168.1.50 by hand (temporary; /etc/netplan/01-network-manager-all.yaml
  still says .10). Agent: `LD_LIBRARY_PATH=install/px4_microxrce_agent/lib:/opt/ros/humble/lib
  install/px4_microxrce_agent/bin/MicroXRCEAgent udp4 -p 8888` (the bin is not on PATH after sourcing).
  Live with AERIXIS px4_msgs (release/1.16, 392e831): OK = vehicle_odometry, vehicle_status_v1,
  sensor_combined, vehicle_control_mode, timesync_status, vehicle_land_detected (+ in: vehicle_command,
  trajectory_setpoint, offboard_control_mode, vehicle_visual_odometry). BROKEN = vehicle_local_position
  and battery_status (now `_v1`; AERIXIS uses the old names), failsafe_flags (payload size error, fields
  changed), vehicle_gps_position (fields changed; no GPS indoors), fmu/in/manual_control_switches (not
  bridged). Fix: px4_msgs from PX4 f31e1c4277 + the two topic names + FailsafeFlags field rename
  (local_position_accuracy_low -> position_accuracy_low), then rebuild core and the Pi image.

## 2026-11-16: onboard v1.1.5 built on the Pi 5; Pi kernel auto-update broke the AI HAT driver

- **Installed 2026-11-16 20:36** (user ran `install.sh` with sudo): `pi5` = v1.1.5 (5b704ba236dc),
  `pi5-prev` = v1.1.4 (690acfd5c7c8); `onboard.env` (drone0, system ID 1) carried over from the v1.1.4
  folder. The camera-lock fixes are now in the image (the hot patches went away with the old container).
  Before the install the AI HAT driver was rebuilt for kernel 6.8.0-1068 (headers installed, `make
  install`, `modprobe hailo_pci`): `/dev/hailo0` back (major 510), `hailo_pci` in modules.dep so it
  loads at boot. Vision status: person-yolo26n-hailo8l-640x640 on the HAT, NanoTrack auto (HAT).
  fc, guardian, as2, manager and web running. The camera service restarts because the A8 does not
  answer: Pi `eth0` has no link (camera cable/power not connected on the bench), not a v1.1.5 fault.
  Pi images (keep the last 3; v1.1.0 deleted 2026-11-16, disk 65 % -> 61 %): pi5 = pi5-v1.1.5,
  pi5-prev = pi5-v1.1.4, pi5-v1.1.1.
- **Pi kernel held (2026-11-16):** `apt-mark hold linux-image-raspi linux-image-6.8.0-1068-raspi
  linux-modules-6.8.0-1068-raspi`; a simulated dist-upgrade installs no kernel package. Other updates
  still run. Kernel security fixes stop until `apt-mark unhold` of the same three; after any kernel
  change rebuild the Hailo driver (headers, `/opt/hailo-src/hailort-drivers/linux/pcie` make all/install).

- **v1.1.5** = v1.1.4 + the three camera-lock fixes of 2026-11-14 (late) + the HailoRT `activate()`
  fix. Tests: tracker 110, planner/runtime/mission manager 366, all pass. Built natively on the Pi
  (`~/aerixis_build`, 21 min with the v1.1.4 build cache): `as2-rescue-onboard:pi5-v1.1.5`
  sha256:5b704ba236dc. Image checks passed on the Pi. Release folder
  `~/AERIXIS_onboard_release/v1.1.5` (`latest`), made with `make_onboard_release.sh --from
  pi@10.55.224.84`. Installed the same evening (see above).
- The source copy for the build is now directly in `~/aerixis_build` on the Pi (the rsync with
  --delete removed the older `~/aerixis_build/aerostack2/` copy and `build_v1.1.4.log`).
- **Pi address changed** with the network: now 10.55.224.84 (was 10.209.175.84).
- **AI HAT without driver since 2026-11-15 16:28:** Ubuntu's unattended upgrades moved the Pi kernel
  6.8.0-1065 -> 6.8.0-1068; the Hailo PCIe driver was built for 1065 only, so `/dev/hailo0` is missing
  and detection falls back to the CPU. Fix: kernel headers for the running kernel, rebuild
  `/opt/hailo-src/hailort-drivers/linux/pcie` (make all / make install), `modprobe hailo_pci`.
  To stop it recurring: hold the kernel packages or turn off automatic kernel updates on the Pi.
- **FC USB:** the v6XRT flight controller's USB was found faulty on 2026-11-15 (garbled at every
  plug-in, "EMI" drops on several cables and computers, also in its bootloader; not AERIXIS, also
  with v1.1.1). The user has since changed the FC.

## 2026-11-14 (late): camera lock dropped the person on the real A8 — 3 bugs fixed, checked live on the Pi

Symptom: with YOLO26n on the HAT the lock flipped LOCKED/COAST and dropped the person within ~1 s
(log: "target left the frame" with NanoTrack still at 0.91, then "identity in doubt for 1.5 s").
Found from the live tracker log on the Pi (hybrid_tracker.log), fixed, then hot-patched into the running
container and watched on the real camera.

1. **Close person counted as "leaving the frame"** (`dual_tracking.py` `_at_edge`): any box touching a
   border was "at the edge". A close person (head in the picture, legs cut off at the bottom, box 307-360
   px of 360) stopped the gimbal after 0.3 s without a detection and was released after 1 s. Now only an
   axis on which the box is small (< `big_box` 60 % of the frame) can be an exit, and "target left the
   frame" is released only when NanoTrack has lost it too (`_tracking_well`).
2. **New OC-SORT ID for the same person released the lock** (`dual_tracking.py` `_on_result`): the HAT
   detector score swings around 0.5 for a moving/close person and the box size jumps, so OC-SORT kept
   giving the same person new IDs (1->2->6->8 in 30 s); waiting for three matching detections took over
   1.5 s and released the lock. A track born after ours was last confirmed (`known_max_id`), alone, on
   NanoTrack's still-confident box (IoU >= 0.5) now re-attaches at once; an older ID (a neighbour) still
   needs three.
3. **Close person rejected as "too wide"** (`detector_models.py` decode): person boxes need height/width
   >= 0.85; a person cut off at the top and bottom (shoulders and arms) scored 0.67-0.70 but was thrown
   away (`aspect_rejected=1`), so the lock got no confirmation for 4 s. A box cut by the border has an
   unreliable aspect: cut top/bottom skips the minimum check, cut left/right skips the maximum.
- Tests: 8 new (`test_dual_reliability.py`, `test_aerixis_port.py`); each fails on the old code. Tracker
  suite 110 passed.
- **Live result (Pi 5 + A8, 2 min, one person moving close and far):** before: 4-6 releases per minute;
  after: 0 releases, LOCKED in 83 of 84 status lines, 4 OC-SORT ID changes re-attached at once, 0 errors,
  0 aspect rejects. HAT detector still starts with the `activate()` change (shared VDevice).
- **Not permanent yet:** hot-patched files in the running container (originals saved as `*.orig`
  next to them). Survives `docker restart`, reboot and `./aerixis stop/start`; lost on `./aerixis restart`
  or a reinstall (container recreated). Needs image v1.1.5.
- **Open (performance):** live 18-25 fps, not 30. The detector loop runs back to back (HAT 90-100 %), so
  NanoTrack on the HAT waits: 33-37 ms live vs 12 ms on the bench (60+ fps whenever the detector is idle).
  `--skip` is logged but ignored ("latest-frame scheduler"). Fix: limit the detector rate while LOCKED.

## 2026-11-14 (night): full software check of the installed v1.1.4 on the Pi (no FC, radio or camera plugged)

- **Pi:** 38.9 C idle, no throttling, 5.13 V supply, 13 GB RAM free, disk 72 % (Docker: 19 GB old images + 12 GB build
  cache reclaimable, not deleted). /dev/hailo0, /dev/ttyAMA0 present; eth0 waits for the camera cable
  (netplan 60-aerixis-camera.yaml present, not readable without sudo).
- **Onboard software:** all 22 processes up (PX4 bridge, estimator, controller, 4 behaviours, rescue runtime, route,
  payload, swarm, geolocator, surface, fc_health, track_logger, 2 rate gates, guardian, mission manager, panel); no
  errors since boot (the 7 "exit code -2" lines are the clean SIGINT at the 21:49 reboot); only the camera link
  restarts (A8 not connected). Mission manager port 8790 open, tree runner registry OK, panel HTTP 200 in 0.15 s.
- **AI HAT, measured on the real Hailo-8L:** chip only (hailortcli benchmark): YOLO26n 66.8 fps, nano_search 298.7,
  nano_template 656, nano_post ~13,400. With the tracker's CPU work around each call, one shared scheduled VDevice:
  detection 23.7 ms (p90 25.5), NanoTrack follow step 12.2 ms (p90 19.9; was 36-65 ms on the CPU), tracked frame with
  detection every 4th frame 12.7 ms median (p90 39 ms on detection frames) -> the HAT side allows ~78 fps; detection
  every frame ~26 fps. Video decoding and the camera's own rate are not measured (no camera).
- **Fixed in source (next image):** `detector_models.HailoDetector` no longer calls the deprecated `activate()` on a
  shared, scheduled VDevice (HailoRT warned; later versions refuse it). Tracker tests 101 pass; re-measured on the Pi
  with the fix mounted in: same speeds, warning gone.

## 2026-11-14 (evening): onboard v1.1.4 built on the Pi 5, release folder

- **Fixes in v1.1.4:** lane ends 1 m inside the area edge (planner); detection starts on the Hailo HAT
  with the operator's YOLO26n when a HAT is fitted and no model was chosen by hand
  (`model_library.default_model`, `HAT_MODEL`); a HAT model whose HAT does not answer falls back to the
  CPU model with a note (`active_launch`); saving the board no longer stores a model (`set_board`); new
  `vision` command (entrypoint, `model_library.py status|hat|cpu|auto`); image ignore list fixed for the
  feature-folder paths (tests/results were copied in). Tests: tracker 101 (8 new), all others unchanged.
- **Build:** the laptop cross-build (QEMU) took 3.5 h for HailoRT alone and then died on a network drop
  (pybind11 download), keeping nothing. Dockerfile: HailoRT now in separate cached steps with retried
  downloads. Built natively on the Pi 5 instead (`~/aerixis_build` on the Pi, separate from the running
  setup): 62 min, `as2-rescue-onboard:pi5-v1.1.4` sha256:690acfd5c7c8. The Pi throttled at 85.6 C during
  the AS2 compile (needs better airflow).
- **Checked on the Pi:** 11 packages, 118 BT node types, XRCE agent, lane-edge fix, HailoRT 4.24.0 +
  tracker Python, YOLO26n + NanoTrack HEFs, onboard service; with /dev/hailo0 passed in: HAT answers
  (Hailo-8L, fw 4.24.0) and the YOLO26n model is chosen automatically.
- **Release folder:** `~/AERIXIS_onboard_release/v1.1.4` (+ `latest`): image tar.gz (859 MB) + sha256,
  `install.sh`, `aerixis`, `copy_to_pi.sh`, compose, README, RELEASE_NOTES. Made by
  `tools/make_onboard_release.sh --from pi@<pi>` (takes the image from the Pi that built it).
  **Installed on the drone 2026-11-14 ~21:55** with install.sh (image 690acfd5c7c8 = pi5, rollback pi5-prev = v1.1.1
  d4940554eff3). After install: guardian, AS2, manager, panel running; FC, radio, camera not connected (bench).
  Then `./aerixis vision hat` (active model person-yolo26n-hailo8l-640x640, detector on the HAT) and a reboot:
  uart0 on, serial console removed, /dev/ttyAMA0 present; v1.1.4 came back by itself with the YOLO26n choice kept.

## 2026-11-14: AERIXIS core guide (PDF)

- `docs/AERIXIS_CORE_GUIDE.pdf` (31 A4 pages): the whole system, every folder of `~/aerostack2` and why it exists,
  the 16 AeroStack2 packages, every AERIXIS change inside AeroStack2 (compared file by file with upstream 19c39730),
  each AERIXIS package and its key files, the two workspaces, launch/docker/deploy, what runs on a drone, one mission
  from map to motors, ROS topics and services, a debugging method, log locations, commands, error message to source
  line, the 13 Nov lane-edge bug as a worked example, tests, where to change what, and an appendix of every AERIXIS
  file. Source: `docs/guide_src/guide.html`; rebuild with `python3 docs/guide_src/build_guide.py` (the appendix is
  generated from the code; printing uses the installed Chrome).

## 2026-11-13 (night, later): lane ends kept inside the area edge

- Planner fix (`aerixis/mission_planning/as2_rescue_planner/as2_rescue_planner/coverage.py`, copied to the GCS with
  `tools/sync_planner.sh`, version 3cd1362f2fb1): lane ends now stay `EDGE_MARGIN_M` = 1 m inside the area edge (at most
  a quarter of a short lane), and a lane cut by a hole or no-fly zone ends at its last point inside the area (it used to
  end up to 2 m inside the hole). Cause: ends exactly on the edge were rounded 0.09 mm outside; the drone stopped 9 cm
  past a lane end and the onboard route check refused the leg along the edge ("Route refused: Requested transit crosses
  outside/excluded area"). Applies to every area, not only "around the drones".
- Tests: 2 new planner tests (the failing SIH geometry with rounding and a 0.5 m overshoot; lanes stop before a hole;
  the first fails without the margin); one test updated for the inset. Planner 92, mission manager 20, runtime 253
  (+ the known LoRa mesh test), avoidance 30, GCS 42 pass. Rescue workspace rebuilt. No Pi rebuild needed: plans are
  made on the GCS.
- SIH flight from GUI 3 after the fix: the edge leg was approved and flown (no route refusal). The flights still ended
  FAILURE for another reason: "Aircraft left the approved leg corridor": after the simulator restart the simulated
  drone drifts 3-4 m north-east of its lines (the first flight of the day stayed within 0.9 m). Not investigated yet.

## 2026-11-13 (late night): GUI 3 Upload and start + flight controls

- GUI 3 **Upload and start** (`src/pages/Upload.jsx`): per drone tree source (planned / XML file), progress steps,
  package confirmation, Upload and validate, Start, Cancel, Reconcile, tree outline; Upload all / Start all with the
  "cannot start" list. Same /api/fleet/command calls and rules as GUI 1. Plan's "Review in Upload" now stays in GUI 3.
- GUI 3 **flight controls** in the menu on every page (`src/FlightControls.jsx`): Safety SAFE/READY, AI avoidance,
  flight mode, RTL, Land, Arm all, Disarm all, Disarm (same server calls as GUI 1's flightctl.js).
- Tested (SIH): plan -> upload -> validated -> Safety READY -> Start -> Operations showed the flight in 3D -> landed.
  The onboard mission ended FAILURE: "SurveyWaypoint failed: Route refused: Requested transit crosses outside/excluded
  area" with an "around the drones" 50 m area (lane ends lie on the area edge). Planner/onboard geometry issue, not
  GUI 3 (GUI 1 sends the same request); not fixed yet. drone0 now has hold_lockout: Reconcile on the ground first.

## 2026-11-13 (night): GUI 3 Plan page; GUI 3 simulation link fixed

- GUI 3 **Plan mission** (`frontend/gui3/src/pages/Plan.jsx`, `src/plan/PlanMap.jsx`, `src/plan/Builder.jsx`): every
  mission (8 built-in + saved ones), New mission / Edit / Copy / Delete (builder ported to React), search area from
  a KML file, drawn on the map, the simulator arena or "around the drones", conditions with accept, parameters,
  emergency action, orbit / role / per-drone job choices (missions 6, 7, 8 plan by themselves), endurance per
  aircraft, Plan and assign, results table. Stage: Leaflet map (satellite, drawing) or **3D view** (area outline,
  lanes drawn once, stations, people, drones); URL `#plan` / `#plan/3d`.
- No second copy of the mission logic: GUI 3 loads GUI 1's modules at run time (`src/gui1.js`: page-plan, missions,
  areadraw, simarena, tree, mapview, core), uses the same saved settings (localStorage `as2gcs.*`) and writes the
  trees where GUI 1's Upload reads them (sessionStorage `as2gcs.assigned`, same tab). GUI 1 change: page-plan.js
  now also exports customMission, SELECTS, LOCAL_RADII, COMMON_REQ, PAYLOAD_REQ, MCOLOR (no behaviour change).
- Fixed in GUI 3 Connect: the simulation link used UDP 14550 (PX4's own port: heartbeat but no drone answers); now
  14555 like GUI 1, and it pairs and re-links by itself once the simulation is ready (never while in Field mode).
- Tested (SIH, 1 drone): arena area, around-the-drones, an area drawn with the mouse, missions 3 and 5 planned,
  mission 6 auto-planned, missions 7/8 choices shown; the GUI 3 plan appears in GUI 1 Upload; GUI 1 Plan still loads.
  Not tested: uploading and flying a GUI 3 plan, several drones (roles and jobs with 2+ aircraft).

## 2026-11-13 (evening): GUI 3 started (React + three.js, Hallmark)

- New `~/aerixis_gcs/frontend/gui3/`: Vite 8 + React 19 + three.js 0.187 (@react-three/fiber, drei), served by
  `backend/server.py` at **/gui3/** from `gui3/dist` only (`npm run build`; node_modules never shipped).
- Styled with the Hallmark skill (installed to ~/.claude/skills/hallmark): theme **Console** (graphite, amber = a person,
  blue = a drone), app-screen rules; fonts bundled offline (@fontsource Host Grotesk, Atkinson Hyperlegible Mono).
  `sloplint --scope app`: clean.
- Pages so far: **Operations** (3D arena: ground grid, the 50 simulated people, each drone at its reported position
  with heading, altitude stalk, trail, name tag; fleet table; selected drone's readings) and **Connect** (link status,
  open/close the UDP link, start/stop the simulator SIH or Gazebo, add simulated drones). Readiness, Plan, Upload,
  Logs and Diagnosis link to GUI 1 until they are rebuilt. GUI 1 and GUI 2 unchanged apart from a "Try GUI 3 (3D)" link.
- Tested against the SIH simulator: start, pair, link up, drone shown in 3D, selection and readings. Not tested yet:
  a drone flying a mission in GUI 3 (motion), the native app window (WebKitGTK) showing GUI 3.
- `tools/release.sh` builds GUI 3 before packaging.

## 2026-11-13: folders reorganized, old BT GUI removed

- **Ground station:** moved from `~/custom_gcs` (now in the Trash) to `~/aerixis_gcs`.
  - `frontend/gui1` (menu on the left, `/`) and `frontend/gui2` (tabs on top, `/gui2/`), sharing
    `frontend/shared`.
  - `backend/` (web server + API, missions, Copilot, simulator control, planner).
  - `as2_link/` (`mavlink_bridge.py`, split out of server.py; fleet / radio_rpc / radio_codec /
    onboard_discovery).
  - `simulation/`, `installer/`, `tools/`, `tests/`.
  - `flight_logs/` (was flight_analysis + fc_usb_profiles).
  - `legacy/` (unused leftovers kept on request).
  - Rover documents moved to `~/Documents/rover_from_custom_gcs`.
- **Old BT GUI removed** (Trash): `classic.html`, `web/js`, `web/css`, the old Leaflet/three copies,
  `bt_execution.py`; endpoints `/api/tree/run`, `/api/command`, `/api/mission`, `/api/mission/stop`,
  `/api/ros/nodes`, `/api/bt/logs` and their bridge methods.
- **AERIXIS core by feature** (package / node / topic / service names unchanged):
  - `aerixis/{drone_link, flight_controller, mission_planning, mission_manager, rescue_actions,
    camera_tracking, collision_avoidance, onboard_tools}`, `framework/` (upstream AeroStack2);
  - all start/stop scripts in `launch/`; `deploy/`, `tests/`, `tools/`, `legacy/`;
  - `rescue_ws/src` now links to the feature folders; `docker/` stays (the Pi uses that path).
  - The main workspace's installed links were retargeted (636), so no full rebuild was needed;
    `tools/build_core.sh` builds both workspaces (one-time `--cmake-clean-cache`).
  - The Pi Dockerfile copies from the new folders into the same image paths.
- 110 old `*.before_*` backup copies moved to the Trash. Full backup of both projects first:
  `~/AERIXIS_backups/` (430 MB).
- **Checked after the move:**
  - tests: planner 90, mission manager 20, runtime 253 (+ the known LoRa test), gateway 25,
    avoidance 30, tracker 15, GCS 42;
  - both GUIs served, old GUI 404;
  - light simulator from the new folders: drone CONNECTED, orbit mission with no KML SUCCESS (4 min 55 s);
  - .deb / .exe / archive rebuilt; the unpacked .deb serves both GUIs.
- **Not done:** Pi image rebuild with the new Dockerfile paths (paths checked, image not built).

## 2026-11-12 (end): native app window; Windows .exe built

- The GCS opens as a desktop application, not a browser tab: `aerixis_gcs/gcs_window.py`, pywebview
  over GTK/WebKit2GTK or WebView2. The HTML/CSS/JS is unchanged.
- **Tested on Linux:** the window loads the full GCS; closing it stops its server.
- **Built:**
  - `AERIXIS-Mission-Control-Setup-1.2.0.exe` (12 MB, NSIS 3.08, no warnings);
  - `aerixis-gcs_1.2.0_all.deb` (2.4 MB).
- **Not tested:** the .exe on a Windows PC; code signing.

## 2026-11-12 (late night): .deb + Windows .exe with setup wizards

- **.deb** (2.2 MB) with a Tk setup wizard on first start (components offered only when this
  computer can run them, desktop icon, start at login).
- **Windows .exe:** NSIS wizard, bundled Python 3.11.9, simulators greyed out "needs Linux". The build
  is scripted, but the .exe is not built yet because makensis is not installed.
- **Tested in a sandbox home:**
  - unpacked .deb program on system Python with the bundled pymavlink;
  - SIH simulation started from it, drone CONNECTED;
  - QGC port heartbeat + GPS 3D fix;
  - orbit mission flying.
- **Bug fixed:** the bundled pymavlink subset on PYTHONPATH broke the simulated drones' gateway;
  `AERIXIS_PYLIB` is now read by server.py only.
- **Not done:**
  - real `sudo apt install` of the .deb;
  - running the .exe on Windows;
  - Copilot download path;
  - simulator on Windows (WSL2) and a simulator package for computers without the AERIXIS core.

## 2026-11-12 (night): GCS 1.2.0 installer, optional components

- `aerixis_gcs/components.py` + `/api/features` + `/api/components`. Simulator / Copilot APIs are
  refused when the part is not installed or is switched off.
- Web app: Simulation mode, the chat button and the Copilot's simulation steps follow the switches.
  Settings → Components dialog. Checked in the browser: all off, then all on.
- `installer/aerixis-setup.sh` (install / add / remove / status / uninstall, user or system install,
  menu entry, login service).
- `tools/build_release.sh` (2.5 MB archive, secret check).
- Sandbox test on this laptop: install, run, remove/add, uninstall. GCS tests: 42.
- **Not done:**
  - Copilot download path untried (no download done);
  - simulator package (the simulators need an existing AERIXIS core + PX4 build);
  - Windows installer (WSL2 for the simulators);
  - a `.deb` / AppImage;
  - Pi image unchanged.

## 2026-11-12 (evening): light simulator (PX4 SIH) beside Gazebo

- **Engine choice:**
  - `launch/sim.sh start N --arena --engine sih|gazebo`;
  - `prepare_arena.py --engine` (stored in `sim_info.json`);
  - `px4_env.sh` / `arena_px4.sh` / `add_px4.sh` start PX4 airframe 10040 `sihsim_quadx` with no
    Gazebo, each drone at its own spawn point (`PX4_HOME_LAT/LON` = arena centre + spawn offset);
  - `sitl_onboard.sh` passes no Gazebo pose to the simulated A8 (it calibrates the arena from the
    estimated pose on the ground);
  - `px4-rc.as2` sets the Gazebo home only for Gazebo.
- **GCS:** `sim_control.engines()` detects what is installed; `/api/sim/start {engine}`; the Connect
  page has a Simulator selector (Light is the default), and 3D-only buttons are hidden for Light.
  The chat model is not unloaded for SIH (no GPU needed).
- **Measured on this laptop (1 drone):**
  - PX4 SIH used about 13 % of one core, 0 % GPU (the 3.6 GB in use is the chat model);
  - PX4 was ready about 2 s after launch.
  - QGC port 14550: heartbeat (PX4, quadrotor), parameter read (SIH_LOC_LAT0), GPS 3D fix with 10
    satellites, attitude.
- **SITL with SIH:** orbit mission with no KML (Copilot "make only a drone orbit mission" flow):
  take-off, person found, orbit at 8–12 m (set 10 m), SUCCESS in 4 min 17 s. Height ±1.5 m:
  AERIXIS controller gains are for the Gazebo x500, not tuned for the SIH quad.
- **Not done:**
  - Windows (needs WSL2 or Docker);
  - installer components / feature switches;
  - multi-drone SIH not flown yet (scripts support 1–4);
  - SIH on the real flight controller not tried.

## 2026-11-12: Copilot fixed and redesigned, missions without a KML, Arm all, Diagnosis, code map

- **Copilot disconnects: found and fixed.** The chat model (llama-server) failed to load with
  `ErrorOutOfDeviceMemory` whenever Gazebo held the GPU memory. It now starts with every layer on the
  GPU when there is room, with part of the layers when there is less, and on the CPU otherwise. If
  the model process dies mid-chat, it restarts once by itself (`llm_planner.py`).
- **Copilot retuned for AERIXIS only:**
  - acts on what the operator says and asks nothing unprompted (defaults are used and listed);
  - answers in the operator's language;
  - the canned example replies are gone from the prompt.
  - New steps: `around_drones`, `arm`, `disarm`, and opening the Diagnosis page.
  - Tests: 34 GCS tests pass, including 9 new ones.
- **Chat panel redesigned** (`aiplanner.js`, `copilot.css`):
  - closes on a click outside it or Esc;
  - shows where the model runs (GPU / CPU);
  - has a Retry button, typing dots, an unread dot, and quick chips.
- **Missions without a KML:**
  - Planner: `local_area` makes a square around the drones (`mission.local_area_kml`). A track
    mission then holds a station instead of flying lanes.
  - New `TrackTarget` ports: `distance_m` (kept at 5–40 m, with the approach speed) and `record`.
  - The A8 tracker gains `MissionRecorder`: 960 px video to `/data/recordings`, stopped when the
    person is lost or the track ends.
  - The ports are written only when used.
  - Plan page: "Around the drones (no KML)" plus the new options.
  - Tests: planner 90 pass (3 new), runtime 253 pass (2 new), tracker recorder 4 pass.
  - The behaviour-tree package was rebuilt here.
- **Arm all / Disarm all** (menu): `/api/arm` sends MAV_CMD_COMPONENT_ARM_DISARM to the AERIXIS
  core, the same path a mission uses. A pop-up names every drone that did not arm and why.
- **Arm all bug found in SITL and fixed (onboard gateway):** a GCS arm ran Offboard + Arm inside
  the gateway's single thread. For about 10 s the drone sent no heartbeat or telemetry ("link lost"
  on every arm), and the answer came too late.
  - Fix (`as2_mavlink_gateway/gateway_node.py`): arm and disarm run in a worker thread; the ACK is
    queued and sent from the MAVLink loop; a repeat request gets IN_PROGRESS.
  - Gateway tests: 25 pass (1 new).
  - SITL after the fix:
    - Arm all: armed in 2 s, heartbeat age 0.6 s throughout;
    - Disarm all: accepted in 0.4 s;
    - a refused arm shows the pop-up with the reason.
  - Seen once in SITL: after a cancel and guardian RTL, the flight-controller bridge refused
    Offboard ("leave Offboard before requesting it again") until the simulation restarted. The
    pop-up now explains this case ("switch to Position or Hold, then arm again").
  - This needs the Pi image too.
- **"Root returned FAILURE" right after Start (operator report): found and fixed (Pixhawk bridge).**
  - Cause: PX4 stays in OFFBOARD after a disarm (Arm test, cancel, mission end). The v1.1.2 bridge
    then refused every new Offboard request ("leave Offboard before requesting it again"), so each
    mission failed within 1.4 s and needed a reset.
  - Fix (`aerixis/flight_controller/as2_platform_pixhawk/src/pixhawk_platform.cpp`): while disarmed, the bridge
    starts a new session. While armed it still refuses to take over someone else's Offboard.
  - Ownership tests: 17 pass (1 new).
  - SITL: Arm all, then Disarm all (PX4 left in OFFBOARD), then an orbit mission with no KML: took
    off and orbited the person at 9.7–9.8 m (set 10 m).
  - The Pi image needs this.
- **Copilot answers that looked like a demo, fixed:**
  - Replies show mission titles and plain words, never internal ids.
  - "Can you only plan / you can't run my software" gets the true answer, with the drones' state.
  - No packages or delivery unless asked.
  - Drone commands ("hold") and off-topic questions never make a mission.
  - Results: evaluation 21/21; GCS tests 37.
- **Orbit-only from the Copilot** ("make only a drone orbit mission"): area around the drone, then
  Orbit person (station watch + OrbitTarget 10 m, 2 laps). Plan complete.
- **Diagnosis page:** every problem the GCS can see, in plain words, with the fix and the technical
  detail.
- **Code map:** `docs/CODE_MAP.md`, covering nodes, topics, behaviour trees, GCS modules, and where
  to change what.
- **SITL check (1 drone):** the Copilot request "track a human continuously at 8 m distance and
  record video" made the area around the drone and applied the plan. The tree (station + TrackTarget
  `distance_m=8 record=1`) was VALIDATED onboard and flown in PX4 SITL:
  - take-off to 15 m;
  - first person seen during the climb;
  - TrackTarget approached at 1 m/s from 36.6 m;
  - stopped at 8.4–8.7 m from that person (ground truth) and held there;
  - the operator's cancel then handed it to the FC guardian RTL.
- **Not done:**
  - Pi image (the new TrackTarget ports and the recorder need it);
  - nothing committed;
  - recording only exists on the real tracker (the simulated camera ignores `record`).

## 2026-11-11: v1.1.3 — bug audit, 2.5 m separation, shared points one by one, automatic pass side

Reports: `docs/BUG_AUDIT_2026-11-11.md` (every problem found, fixed and open) and
`docs/AVOIDANCE_STAGE5.md` (what changed in the avoidance, the learning runs, results).

- **Audit:** 452 automated tests pass (runtime 252, manager 20, planner 86, avoidance 30, tracker bridge
  15, gateway 24, GCS 25); bridge ownership tests 16. No new failure from tests; the list in the audit
  comes from the flight log, the FC bench work and code reading.
- **Fixed:** a landing past its time limit is handed to PX4 LAND (FC guardian) instead of being
  cancelled into a low hover (`engine.py`, `runtime_node.Driver.fc_land`).
- **2.5 m** in the onboard profile, panel default, SITL, planner corridor and GCS Plan page. The gate and
  the avoidance add GNSS error and radio delay on top (about 4.5 m kept with RTK over the base station,
  7 m and more with ordinary GNSS). Return heights still step by at least 3 m; the avoidance's height
  band now equals the gate's vertical rule (4 m).
- **Avoidance** (`coordinate.py`): pass side = the shorter curve given where the other drone is; a queue
  at a shared waypoint waits up to 30 s (10 s for wide separations) before ending the leg short; the
  rule-based planner is the pilot at every separation (`avoidance_policy: auto`), the brain selectable.
- **Planner:** lanes of two drones closer than the corridor are trimmed, not refused
  (`corridor_trim_lanes`); the GCS's vendored planner copy is synced.
- **Learning:** three new situation families (same waypoint, same goal, lanes too close). Planner
  re-tune (cross-entropy) and two PPO runs of the brain (v5, v6) did NOT beat what was shipped: kept
  `models/coordinated.json` and brain v4. Unseen-seed result of the planner at 2.5 m: 810 encounters,
  0 collisions, 0 under 2.5 m, 810 finished, closest 2.87 m.
- **Verified in PX4 SITL:** one drone only (geotag mission SUCCESS with all changes). **Not verified:**
  two drones in PX4 SITL at 2.5 m; anything on the Pi; real aircraft.
- Pi image `as2-rescue-onboard:pi5-v1.1.3` built on the laptop (not copied to the Pi; the Pi still runs v1.1.1).

## 2026-11-07: all vision on the AI HAT, GCS redesign, mission completion pop-ups

- **Detector on the HAT:** the operator's YOLO26n (640, person) is a built-in model
  `tracker/models/person-yolo26n-hailo8l-640x640` (HEF from the 2026-11-05 conversion with 16-bit heads; AP50 0.495 vs
  0.532 float on 128 held-out images — accepted by the operator; Hailo's level-4 AdaRound recipe ran on the CPU only and
  would take days). Select it on the panel (Camera & AI) on the Pi.
- **NanoTrack on the HAT:** split into three networks (template, search, post; the head's two-input correlation runs
  on the CPU, 0.1 ms), compiled for Hailo-8L (`~/hailo_convert/nanotrack`: split_nanotrack.py, convert_nanotrack.py,
  make_manifest.py; the search net needed `global_avgpool_reduction` on its 64x64 pool). Emulator vs float on 200
  validation crop pairs: centre median 0.83 px (p99 4.6 px), score diff p99 0.0015 — passed. Installed in
  `tracker/model/nano/hailo/` (+ nano_hailo.json, stream names checked with HailoRT 4.24 in the image).
  Runtime `tracker/src/nano_hailo.py`: the detector worker opens the HAT once (HailoRT scheduler, NanoTrack priority 20)
  and serves NanoTrack over a pipe; `A8_NANO_BACKEND` default `auto` (HAT when available, else OpenCV); a HAT error
  switches back to OpenCV at the next lock. OC-SORT stays on the CPU (not a neural network, < 1 ms).
  Tests: test_nano_hailo.py (float stand-in through the real pipe: boxes within 1 px of OpenCV TrackerNano), all
  tracker tests pass. **Not yet run on the Pi with a HAT.**
- **AI HAT load:** worker measures HAT busy time -> "HAT: NN %" on the tracker video, telemetry `npu_pct`/`nano_engine`,
  `/tmp/aerixis-vision-stats.json`; onboard panel Home tile "AI HAT" and a live line on Camera & AI.
- **GCS:** redesign after Hallmark rules (`aerixis_gcs/frontend/shared/ui/css/hallmark.css`, see GUI-README) and mission completion
  pop-ups per drone and for the whole mission (`missiondone.js`). Missions unchanged.

## 2026-11-06: v1.1.2 — Pi no longer disturbs manual flight, FC USB carries DDS, review of the GPT repair

**Crash cause (flight log 04_21_34.ulg, found by the GPT/Codex session of 2026-11-05, confirmed here
in the code):** the v1.1.1 Pixhawk bridge (`aerixis/flight_controller/as2_platform_pixhawk`, upstream AS2 logic)
streamed `vehicle_rates_setpoint` (zero rates, thrust 0.15) about 80 times a second whenever PX4 was
armed outside Offboard and AS2 had not yet seen an Offboard exit, i.e. every time the pilot armed and
flew in Position mode with the Pi running. PX4's rate controller read it next to its own setpoints:
39 % of thrust samples were 0.15. **The Pi still runs v1.1.1: do not fly with it connected.**

- **Bridge rewrite (GPT, reviewed and kept):** IDLE (publishes nothing) -> asking for Offboard
  (OffboardControlMode heartbeat only, no setpoints) -> ACTIVE only after PX4 itself reports Offboard.
  Leaving Offboard (sticks, RTL, LAND, failsafe), disarm, FC feedback loss or a reboot revoke the
  session and drop old targets; re-entering Offboard does not resume. Arm/Offboard service replies
  wait for PX4's confirmation. Body-rate and attitude output removed (velocity/position only).
- **Fixed here:** GPT's bridge revoked Offboard at the first 0.5 s pause in controller commands. In
  SITL (PX4 1.16, geotag mission) that dropped Offboard in the middle of a person approach (the
  mission pauses its references up to ~2 s between operations; in bypass mode the controller then
  waits) -> PX4 Offboard-loss failsafe, mission FAILURE, 0 geotags. Now a pause is a bounded STOP:
  zero velocity (never the old target) for up to 3 s, then the session is revoked as before.
  Tests: `tests/test_control_ownership.py` (bridge process, synthetic FC) updated + 1 new case.
- **Fixed here (2):** GPT's bridge sent the disarm once and waited 5 s for PX4; after an AS2 landing
  the controller holds hover height, so PX4's land detector never fired ("Disarming denied: not
  landed") -> LandBehavior "Could not disarm" -> mission FAILURE with the drone armed on the ground.
  Now, while a disarm is pending and AS2 is LANDED, the bridge commands a 0.7 m/s descent (PX4's land
  speed; on the ground it only lowers thrust) and repeats the disarm every 0.5 s, up to 10 s.
- **Fixed here (3):** GPT's bridge refused a second arm/disarm request while one was waiting. The
  land behaviour disarms after touchdown and the mission tree's own `Disarm` step asks again a moment
  later -> refused -> mission recovery -> a second landing on a disarmed drone -> FAILURE. Requests for
  the same state now wait together and get PX4's answer; opposite requests are still refused.
  Bridge tests: 16 pass (new: two disarm requests share one confirmation).
- **FC USB = uXRCE-DDS when the Pi is plugged in, MAVLink when QGC is** (V6X-RT has one USB serial
  port, `/dev/ttyACM0`; PX4 1.17's USB auto-detect knows MAVLink/nsh/u-blox only):
  `aerixis/onboard_tools/fc_usb_dds_handover.py` — the Pi sends a heartbeat, then over the MAVLink shell
  `uxrce_dds_client start -t serial -d /dev/ttyACM0` and `mavlink stop -d /dev/ttyACM0`, then starts its
  agent. `onboard_links.cmd_fc` runs it automatically when the FC port resolves to ttyACM*, and the
  FC-health MAVLink tap is dropped when it is the same port. No PX4 parameter or SD-card file needed
  (SYS_USB_AUTO stays 2). Verified on the real V6X-RT from the laptop: 52 /fmu topics, odometry 99 Hz,
  vehicle_control_mode 2 Hz. After a handover the FC keeps DDS on USB until it is power-cycled.
  (The SD extras.txt of 2026-11-04 no longer exists; UXRCE_DDS_CFG is 0.)
- **FC setup after the firmware flashes (NOT changed, operator to decide):** no motor outputs assigned
  (PWM_AUX_FUNC1-4 = 0; flight log had 101-104, 1100-1900 us), power module off (SENS_EN_INA228 0,
  BAT1_N_CELLS 0), TFmini off, speed limits 10-12 m/s. List:
  `aerixis_gcs/flight_analysis/agam_arap00125_20261106/restore_from_flight_log_PROPOSED.txt`.
- Compass/GPS today (operator OK for each change): CAN GPS's compass has a ~-1.27 G X bias -> off
  (UAVCAN_SUB_MAG 0); TS100 on GPS2: its IST8310 compass (I2C) is the compass, its GPS serial is off;
  RTK GPS on CAN2 is the only GPS (SENS_GPS_PRIME 0, blending off). CAN1 port: no frames (empty or faulty).

## 2026-11-02 (later): v1.1.0 — coordinated AI avoidance, Copilot runs the GCS, own person model in SITL, FC link "both"

Software version **1.1.0** (`VERSION` in ~/aerostack2 and ~/aerixis_gcs; shown on the onboard panel;
Pi image `as2-rescue-onboard:pi5-v1.1.0` = `pi5-laptop`, built on the laptop, NOT yet copied to the Pi).

- **Coordinated avoidance** (operator: both drones swerved at the squares' shared edge, wandered and
  came back). `as2_rescue_avoidance/coordinate.py`: right of way (a drone holding still is flown
  around; same direction -> the one behind follows; otherwise the lower drone number goes first),
  the other drone YIELDS by slowing on its own lane (time-to-breach test, not closest point: a CPA test
  let a follower creep in), a drone that must go around flies ONE planned cosine curve (side chosen
  once, right-hand unless the area edge is in the way, run-in/out <= 25 m, at most one wanted miss + 4 m
  wide, else it waits); goal blocked > 10 s by a hovering drone -> the leg ends a few m short. ORCA only
  as the last resort (would come inside the gate margin within 4 s). Onboard: `avoidance_policy`
  auto (default) = coordinated at separation <= 5 m (RTK, SITL 3 m), the brain at wider ones.
  Simulator: new family `squares` (lane ends of neighbouring squares), weave metric, finished drones
  leave after 5 s. Tuned by cross-entropy search (`tune.py`, 10 x 20 x 216 episodes, score 19.6 -> 15.5,
  `models/coordinated.json`, installed with the package). Unseen seeds (540 per rule):
  3 m RTK: 0 collisions, 0 under separation, 540/540 done, weaves 1.5 (brain 8.2), detour 3.2 m (4.7),
  time x1.12 (brain x0.99: the yielding drone waits). 10 m GNSS: 1 episode 3 cm under 10 m and 3 not
  finished (brain 0 / 0) -> auto keeps the brain there. Tests: test_coordinate.py (10),
  CoordinatedLayerTests (3). NOT yet flown in SITL with the new code (the run was stopped for the Pi build).
- **Copilot operates the GCS**: answer schema has `actions` (open_page, sim_start/stop/add/3d/cameras,
  use_arena, apply_plan, accept_conditions, generate, upload, start, cancel, reconcile, ai_on/off, rtl,
  land, safety, mode). Server checks every step (real drones, sim steps only in Simulation mode,
  questions get no steps, fixed order incl. Safety before Start, no re-plan on a plain "start",
  conditions always accepted by the operator's Confirm before trees, steps the operator named but the
  model left out are added). Drone-changing steps run only after "Confirm & run" in the chat;
  `web/ui/js/copilot-actions.js` uses the same functions as the GCS buttons. Prompt "tuning" (no weight
  training): `tools/llm_eval.py` 21 commands in Hinglish/Hindi/English, 15/20 -> 42/42 (x2 runs).
  Found in the browser run and fixed: trees were made without the conditions accepted ("Before you
  leave Plan" dialog), camera pitch from the words ignored, my_tasks without jobs.
- **Operator's person model in SITL**: probe camera over 36 arena people (scratchpad probe_cam*.py):
  YOLO26n best.pt single-frame detection -45 deg 58-71 %, -60 deg ~50 %, -75/-90 deg 0-17 % (trained on
  side views: it barely sees a person from straight above) -> search with a -45 deg camera when the
  model decides. Camera window (`sim_cameras.py` + `detector_worker.py`, own process, GPU, 10 ms/frame)
  runs the model on every drone (magenta boxes) and publishes droneI/vision/detections; the simulated
  tracker `detection_source` auto/model/truth picks up only people the model has a box on (lock then
  kept like a tracker). Tests: 2 in test_sim_arena.py; test_vision.py fixed (missing hfov params).
- **FC link "both"** (onboard panel + Pi GUI): XRCE agent on Ethernet (UDP) AND the UART at once;
  PX4 uses one (UXRCE_DDS_CFG). Fixed: Ethernet mode was treated as SITL and dropped the FC USB
  health tap (now only dropped when the port does not exist).
- **GCS restart stopped the simulation** (sim.sh ran in the GCS's process group): now its own session.
- Reminder set for 18:30 (scheduled task pi-image-upload-reminder) to copy and run the image on the Pi.
- 2026-11-04: Pi 5 (10.245.22.84, phone hotspot) runs v1.1.0 (rollback tag pi5-prev). Bug found there and
  fixed (be80cef, hot-patched in the container, image rebuild on the laptop): FC link "both" started the
  Ethernet agent without the XRCE library path. New FC = PX4 FMU v6X-RT, PX4 1.16.2, with XRCE-DDS off
  (UXRCE_DDS_CFG 0; USB is not a CFG choice in PX4 1.16): enabled over USB from the laptop with two lines
  appended to the SD card's etc/extras.txt (its other project's content kept, backup made) and
  SYS_USB_AUTO 0 -> verified on the laptop: 52 /fmu topics, odometry 90 Hz. USB no longer carries MAVLink.
  Pi settings: fc_mode both, fc_device = the FC's USB by-id path. Not yet seen connected on the Pi.
- 2026-11-04 (night): v1.1.1 image on the Pi (d4940554eff3) with every fix built in: A8 gimbal idle
  command limit + motor watchdog + clear "motors not responding" startup message + centre tolerance 5 deg;
  onboard CPU cut (rclpy default QoS-event handlers off in node_main, runtime reads the system clock):
  rescue_runtime 49 -> 36 %, Pi 94 -> 85 % busy; tracker 18.2 fps median (p90 26.7). Still open: idle
  gimbal soak test with nobody in view; NanoTrack on the AI HAT (needs the Hailo DFC); BATTERY_RESERVE
  abort latched on the bench (reconcile on proper power).
- Committed in the export repo: f672b21 (v1.1.0) and a follow-up (build retries, Copilot fixes); not pushed.
- Pi image builds failed twice on the network (GitHub timeout in rosdep update; "Could not resolve
  packages.ros.org" after a Wi-Fi reconnect at 13:03): Dockerfile now retries apt downloads and the
  rosdep steps; build runs with --network host. Restarted 13:35.
- Quick 2-drone SITL check (60 x 40 m, 2 squares, AI on both, all driven by the Copilot): both
  missions SUCCESS, onboard mode "coordinated", brief yields, closest 19.8 m (no planned curve was
  needed, so the curve is still only verified in the encounter simulator). Found and fixed on the way:
  the Copilot made trees twice for an auto-planning mission (uploaded trees replaced), reported an
  upload that drone0 refused (packages not confirmed), and its start opened a dialog per drone; a
  leftover model server from the eval filled the GPU. Minor, not fixed: after a page reload the GCS
  restores an old tree assignment for drones no longer in the fleet (drone2/3).

## 2026-11-01 (arena run): full 300 x 300 m mission planned on the GCS — take-off failures found

User request: plan on the GCS (not a built-in mission 6/7) a mission over the whole arena, 2
search/geotag drones + 2 delivery drones with 10 packages each (5 servos x 2 drops), 2 m/s, done
within 50 min, all 4 cameras and Gazebo visible.
- GCS: the mission builder got a "Delivery drones" option (custom missions with coverage + geotag
  may name delivery drones; aerixis_gcs/frontend/shared/ui/js/builder.js, page-plan.js, mission_store.py).
  Saved as "Arena search, geotag & deliver": KML = full arena, 15 m, 17 m lanes, survey 2 m/s,
  approach 1 m/s (2 m/s made an approaching drone exceed the 100 deg/s rate limit and abort
  AIRCRAFT_UNSTABLE), return/delivery 2 m/s. Plan: drone0 16 wp ~21 min, drone1 18 wp ~24 min.
- SITL payload profile: `SIM_PAYLOAD_SERVOS` default 1:2,2:2,3:2,4:2,5:2 (10 packages).
- Lane gate hole: right after take-off (home set, no leg yet) a person seen on the way made drone1
  fly a 41 m diagonal. vision_ops.lane_gate now defers there too ("on the way to the first lane").
- Take-off failures, causes measured (all fixed; the first and third also apply to real drones):
  1. "No climb 20 s" while PX4 was spooling up: Gazebo ran at 0.5-0.77x real time under the
     4-drone load, so 20 s on the companion clock was ~7 s for PX4 (ulog: thrust 0.25 -> 0.75 over
     6 s, lift-off at 7 s, then stopped). The take-off waits (arm 8 s, climb 20 s) now run on the
     FC's own clock (failsafe_flags.timestamp, sent at least every 0.5 s: sim time in SITL, boot
     time on a real FC), capped at 3x on the wall clock (engine.takeoff_waited, FC_CLOCK_LIMIT).
  2. A 1 s data gap (simulation stall) while TAKING_OFF on the ground cancelled the take-off. The
     3 s ground grace (DISARMED/LANDED) now also covers TAKING_OFF while speed < 0.3 m/s
     (safety.GROUND_SPEED_MPS); once it climbs the 1 s limit applies.
  3. AS2 `SynchronousServiceClient` waited forever for a service response. Under load the
     controller's set_control_mode response was lost ("failed to send response ... (timeout)"):
     the take-off behaviour froze in "Setting control mode", never sent a reference, ignored its
     cancel, and the drone stayed ARMED on the ground in TAKING_OFF (LAND refused from there).
     The client now takes an optional response timeout (default unchanged: wait forever) and
     `BasicMotionReferenceHandler::setMode` asks up to 3 times, 3 s each (as2_core,
     as2_motion_reference_handlers; rebuild the behaviours and controller, both link it).
  Gimbal model mass set to the real A8 mini (4 x 0.024 kg, was 4 x 0.1 kg; inertias scaled):
  aerixis_gcs/simulation/aerixis_sim/models/gimbal_a8/model.sdf. Not the take-off cause.
- GCS Upload kept the last package ID after a start; a re-run reused it and the drone (rightly)
  refused the load. A started mission now clears the ID so the next load gets a new one
  (page-upload.js packageSpent; IDs carry seconds).
- Recovery after a data gap: a 1 s gap cancelled a take-off at 7 m; ReturnToLaunch then failed on
  its first tick ("Fresh valid aircraft position required", data back 0.3 s later), the tree's
  RequestRecovery held and the drone hovered armed with the mission FAILED (operator landed it).
  ReturnToLaunch/ManagedLand now wait up to 5 s for fresh FC data before failing
  (engine.RECOVERY_DATA_WAIT_S, DATA_GAP_REASONS).
- In-flight data gaps (AS2 pose/platform topics paused >1 s in bursts while IMU kept arriving; the
  onboard stacks run at nice 10 next to Gazebo) also failed survey legs. New runtime parameter
  `vehicle_max_age_s` (default 1.0 s = aircraft unchanged); the SITL profile sets 2.0 s
  (`SIM_VEHICLE_MAX_AGE_S`, sitl_onboard.sh). Readiness-lost messages now print each input's age.
  This is a laptop-load accommodation, not a flight fix.
- After a geotag the camera goes straight back to searching (user request, onboard only, no GCS
  tree change): ReleaseTargetLock points the gimbal back to the search attitude and pauses new
  selections for at most 1.5 s (POST_TAG_SUPPRESS_S; the tree's suppress_s 8 s is now an upper
  limit). A re-lock on a person already geotagged / served / claimed by a peer is dropped on its
  first locked frame (any image position, not only once centred) with a 1 s pause
  (REJECT_SUPPRESS_S). Before: the tracker re-selected the person just geotagged and the camera
  slewed after them for seconds during ResumeCoverage. Planned sweep for this mission is 0: at
  15 m the 65 deg camera sees 19.1 m across, more than the 17 m lane spacing.
- Delivery drone aborted AIRCRAFT_UNSTABLE (roll/pitch rate 63 deg/s, tilt 0.3 deg) with 2
  packages left: FlyToTarget stepped the velocity reference from hover to ~2.8 m/s. RosDriver now
  limits the horizontal velocity reference to 1.5 m/s^2 (VELOCITY_ACCEL_MPS2), starting from the
  measured velocity; stop/hover stay immediate. Applies to every velocity motion (aircraft too).
- Run 3 result (16:29 start, all fixes above except the last three, which were installed after):
  search drones flew their lanes (east-west, 17 m apart, no diagonal detours). Geotags: drone0 20,
  drone1 9 (29 of 50 people). Deliveries: drone3 10/10 (SUCCESS, ~21 min), drone2 8/10 then the
  abort above. drone1 covered only 2 of its 9 lanes: at 23 min its SafetyGate(PeersFresh) failed
  (mesh said peers stale, ~1-3 min after both delivery drones' missions had ended) and it
  returned. Cause NOT found yet — open. drone0 was still on its last lane at 44 min.
  Timing: Gazebo ran at 0.5-0.77x real time, so 2 m/s is ~1.2 m/s on the wall clock, and each
  geotag (pause, approach at 1 m/s, geotag, resume) costs 15-35 s. The 50-min target is not met
  on this laptop; the planner's flight estimate (21-24 min) ignores geotag detours.
- Not yet flown in SITL: recovery data wait, vehicle_max_age_s 2 s, post-geotag release, velocity
  acceleration limit (all unit-tested, installed; need an onboard restart and a new run).
- GCS simulation auto-stop (user request): Connect -> Simulation panel checkbox "Stop PX4 SITL +
  Gazebo when all missions end" (on by default, saved in config/simulation.json). The GCS server
  checks every 2 s (thread sim-auto-stop, aerixis_gcs/backend/server.py; logic SimControl.auto_stop_tick and
  fleet_finished in sim_control.py): only in Simulation mode, only after a mission ran since the
  simulation started, and only when no drone runs a mission and every drone reports fresh status,
  disarmed and DISARMED/LANDED. After 60 s in that state it runs `launch/sim.sh stop` (PX4, Gazebo,
  camera window, onboard stacks; the GCS keeps running). A new mission resets the countdown; a
  drone with stale/unknown state blocks it. The panel shows the countdown with "Keep running"
  (skips auto-stop until the next simulation start). POST /api/sim/auto_stop {enabled|keep_running}.
  Tests: aerixis_gcs/tests/test_sim_auto_stop.py (6).
- GCS mission archive + mission time (user request): aerixis_gcs/mission_archive.py, driven by the
  same 2 s server thread. Folders ~/AERIXIS_Missions/Simulation/Mission_N and
  ~/AERIXIS_Missions/Real_Hardware/Mission_N (AERIXIS_MISSIONS_DIR to move), one sub-folder per
  drone: status.json, track.csv (1 Hz: lat/lon/alt, x/y/z, speed, battery, operation, armed,
  packages left), events.jsonl (operation/execution changes), geotags.json/.csv, tree.xml,
  route_bundle.json, payload_load.json; summary.txt/.json with mission time (first start -> last
  end), per-drone time/result/geotags/packages/distance flown. Simulation also copies onboard/
  (BT event journal gzip, onboard logs sliced to the mission window, rescue + payload journals,
  PX4 .ulg). Real hardware: only what crosses the link; full onboard logs stay on the Pi. A mission
  opens at the first drone start and closes 30 s after the last drone ended. GCS: Operations shows
  the live mission clock + each drone's time; Logs & data -> "Mission archive" lists saved
  missions (time, results) with "Open folder". APIs GET /api/archive, POST /api/archive/open.
  Uploads carry gcs_label (mission name) which the server strips before forwarding. Tests:
  aerixis_gcs/tests/test_mission_archive.py (4). Not yet seen with a live mission.
- Offline AI mission planner (user request): Plan page card "AI mission planner". The operator
  types the mission in their own language (Hinglish/Hindi/English); a local model fills the Plan
  form: mission (built-in or custom features), parameters, each drone's role, orbit drones,
  emergency. "Apply to plan" puts it in the normal form; the operator still accepts the conditions
  and the existing planner makes the BT trees (the model never writes trees or commands drones).
  Runtime: llama.cpp b12024 Vulkan build (~/aerixis_llm/runtime/vulkan; the published CUDA build
  needs glibc 2.38, Ubuntu 22.04 has 2.35) + Qwen3-4B-Instruct-2507 Q4_K_M (2.5 GB,
  ~/aerixis_llm/models), on the RTX 4050 (--device Vulkan1; the Intel iGPU is Vulkan0). Both
  downloads SHA-256 verified. llama-bench: prompt ~3000 tok/s, generation ~60 tok/s. Measured in
  the GCS: 4-6 s per answer (~50 words/s), model load + warm-up 14 s once (kept loaded; first use
  without warm-up took 17 s because Vulkan compiles its shaders). Output forced to a JSON schema;
  the server (aerixis_gcs/llm_planner.py) clamps parameters to their limits, refuses delivery roles
  for drones without packages, switches search_deliver without a delivery drone to geotag,
  checks lane spacing against the camera footprint (exact formula), forces "needs info" when no
  area is loaded, and appends the current area/drone state to the operator's message. APIs GET
  /api/llm/status, POST /api/llm/start, /api/llm/chat. Tests: tests/test_llm_planner.py (8).
  Known: Hindi typed in Devanagari is answered in Hinglish (Latin letters); a GCS restart reuses
  the running model (it then keeps running after the GCS stops; ~2.7 GB GPU memory).
- Run 4 (20:40, end-to-end test of the new GCS features): 4-drone arena started from the GCS;
  planned only through the AI chat ("mere 4 drone hai. 2 drone sirf search aur geotag karein,
  baaki 2 ... packet drop karein ... 2 m/s") -> search_deliver, drone0/1 search, drone2/3
  delivery, 15 m, 17 m lanes, 2 m/s, approach 1, RTL (7.8 s); Apply + accept -> trees (16 wp
  each, ~20 min). Operator set endurance 60 and airborne wait 600 by hand. Results: mission time
  32:16 (GCS clock + archive Mission_1), 10 geotags, 10 packages delivered (drone2 7, drone3 3;
  the archive summary said 0 - fixed after, see below), delivery drones SUCCESS. drone1 FAILED at
  8 min: "Peer freshness/separation unavailable" (1 s mesh gap). drone0 FAILED at 22 min:
  AIRCRAFT_UNSTABLE when it braked from 2 m/s to hover on detecting a person (PauseCoverage;
  roll/pitch rate ~42-49 deg/s, limit 45 deg/s for 0.5 s) - OPEN. Auto-stop worked: 60 s after
  the last landing PX4 + Gazebo + onboard stopped, message "stopped automatically".
- Peer-data gaps (fix for drone1, unit-tested, not flown yet): swarm_agent marks peers stale after
  max_peer_age_s 1.0 and the runtime read the swarm status with a 0.5 s age, and survey legs
  failed at once. Now (engine.peer_state, PEER_GAP_HOLD_S 5, SWARM_STATUS_AGE_S 1.5): after a
  fresh and separation-safe state, missing/stale peer data holds position (PeerGapHold; the leg
  is cancelled and sent again when data is back; vision responses hover too) and the flags stay
  true for the tree's SafetyGates; longer than 5 s, or fresh data saying "too close", fails as
  before. Reset per mission. Tests: test_peer_gap.py (4); runtime 237 pass.
- GPU memory: the Gazebo 3D window crashed (OGRE buffer upload segfault) next to the planner model
  at 8k context (3.6 GB). Model now 4k context, q8_0 KV cache, -ub 256: 2.7 GB; Gazebo window ok.
- Auto-stop no longer depends on the Connect page polling the simulation state (checks PX4 itself
  before stopping). Archive: package counts keep the highest value seen during the mission (drones
  reset after it), logs without time stamps are copied (last 5 MB), PX4 .ulg are gzip-compressed
  (were 270 MB each, 1.1 GB per mission). Track rows every 2 s.
- Braking abort fix (as2_motion_controller, aircraft too): a hover requested while moving froze the
  reference at the current position, the PID asked for an instant 2 m/s change and the roll/pitch
  rate passed 45 deg/s (AIRCRAFT_UNSTABLE at PauseCoverage). The hover point is now ahead along
  the horizontal velocity by hover_stop_ahead_s (1 s = 1/kp, max hover_stop_max_m 5 m): the first
  command equals the current velocity, an exponential stop (<= ~2 m/s^2 from 2 m/s).
  controller_handler hoverStopOffset + tests/hover_stop_gtest.cpp (3). Run 5 (Mission 2, 30:09):
  no instability abort at any detection stop; 12 geotags, 12 packages.
- Height layers: run 5's two search failures were delivery drones at the search height inside
  the separation margin (SeparationSafe gate). Delivery drones now fly at
  delivery_altitude_m (GCS parameter, 0 = search + 5 m = 20 m at 15 m; planner DELIVERY_LAYER_M);
  swarm.separation_safe also accepts a vertical gap >= 4 m + (|vz own| + |vz peer|) x (age + 0.5 s)
  (VERTICAL_SEPARATION_M; frames carry vz; a peer without vz is not vertically separated).
  Tests: test_height_layers.py (4), planner test_delivery_drones_fly_above_the_search_drones.
  Run 6 (Mission 3, 25:10): no separation failure; delivery 9/9 geotags served.
- Run 6's search drones stopped 2 m short of a lane end on the area edge for ~10 min: AI avoidance
  had been switched ON fleet-wide through /api/avoidance ~2 min into the mission (the GCS AI
  button, confirm dialog) and its ORCA shield keeps 1.5 m inside the area edge while "reached"
  needed < 1.5 m. avoidance.leg_command: within STALL_REACH_M 4 m and held < 0.3 m/s for 3 s ->
  reached. Unit-tested, not flown.
- Run 7 (Missions 4+5): start-up failures, OPEN. Sim1: PX4 armed but the arm service response was
  lost ("failed to send response"), the tree retried, PX4 kept leaving and re-entering OFFBOARD
  every ~1.7 s while armed on the ground, the model tipped to 36 deg (AIRCRAFT_UNSTABLE) and RTL
  was refused (not flying); left armed on the ground until disarmed by hand. Sim2: armed then PX4
  disarmed within 3 s ("FC did not arm within 8 s"). Its ulog shows the uXRCE-DDS time sync
  resetting every ~12.5 s ("time jump detected") - the simulation runs slower than real time.
  Likely cause of the OFFBOARD flapping; not investigated further.
- AI avoidance per drone (user request): the sidebar AI button opens a chooser (each drone's role,
  current state; "Payload drones only" default, All, None); Apply switches it ON for the ticked
  drones and OFF for the others (/api/avoidance with drone_ids). flightctl.setAiDrones /
  payloadDrones (drones whose assigned tree drops packages). The planner's plan carries ai_drones
  (default: delivery drones) and Apply sets them.
- AERIXIS Copilot (user request): the AI planner is now a floating robot-drone button in the
  bottom-right corner of every page (hide/show, greeting bubble "Hey! Use me to plan the
  mission" on GCS start). Chat answers in the operator's language and only about AERIXIS drones,
  missions, the GCS and its software (scope rule in llm_planner.RULES; not a fine-tuned model).
  Every proposed plan is an editable card: mission, the mission's parameters (limits enforced),
  per drone role / AI avoidance / endurance; "Apply to plan" fills the Plan form and sets the AI
  drones. "Instant plan" plans at once without the model from the KML and each drone's own
  set-up (camera drones search, payload drones deliver, lane spacing from the camera footprint,
  2 m/s, AI on the delivery drones). web/ui/js/aiplanner.js (mounted in main.js). Per-drone height
  and speed are not planner inputs yet (one height/speed for all search drones; delivery height
  separate).
- Run 8 (Mission 6, started by the operator from the GCS, ~24 min when last checked): AI on the
  delivery drones only; search drones 11 + 13 geotags still flying at 23-24 min with no failure;
  delivery 9 + 9 packages.
- 2026-11-02 fixes from the operator's report:
  - Copilot answered garbage (",6#&-*=C3<2)E#;", then a JSON error): the 8-bit attention cache
    (-ctk/-ctv q8_0) with flash attention on this Vulkan build corrupts the output. Removed (f16
    cache, 4k context, 3.0 GB). Verified: sane answers in ~1.5 s.
  - Gazebo 3D window crashed at start (OGRE segfault) while the model held GPU memory; started
    first, both run (model 3.0 GB + Gazebo). The GCS now stops the model before starting the
    simulation or the 3D window (LocalPlanner.release_gpu); it reloads on the next chat.
  - Loading a KML drew the lanes of the mission chosen last (e.g. only mission 7's 2 search drones):
    loading an area now shows only the boundary; lanes are drawn when the mission is planned
    (Copilot Apply -> Plan.previewLanes draws one band per search drone without assigning trees;
    trees after the conditions are accepted).
  - Copilot "Step-by-step": one question at a time with buttons and an input (area, what the
    drones do, roles / orbit drones, height, lane spacing from the camera, speed, AI drones,
    emergency) -> editable plan card. The chat model is told to ask one question at a time in the
    same order and to refuse other topics without answering them.
  - Geofence (onboard, engine.fence_check): once inside the KML search area during the mission,
    more than 5 m outside it for 1 s (except take-off, return, landing) latches GEOFENCE_BREACH,
    stops motion and the recovery branch flies the mission's emergency action (RTL or LAND).
    Launch points outside the area and the transit are allowed. Mission conditions say so.
    Tests: test_geofence.py (3). Not flown yet. Delivery drones' trees set no search area, so the
    fence applies to the search drones only; PX4's own geofence is still configured separately.
- Mission 8 "My drones, my tasks" (2026-11-02, user request: every drone may search, geotag AND
  drop; jobs and sensors per drone): planner per-aircraft features may now differ in camera,
  payload, geotag, drop and orbit (only type/finish/emergency are shared); each drone gets its own
  drop permission (delivery_policy) from its own tree; delivery drones need a search drone that
  geotags. GCS Plan page: mission 8 with a job table per drone (Search, Camera, Geotag, Drop,
  Orbit, Deliver) limited by what the drone reports (no camera -> lanes only; no servo -> no
  drop/deliver; camera can be switched off when removed); a drone with no job stays down; auto
  plans on accept. Copilot: same table in the plan card, "My own mix" in Step-by-step, the model
  fills plan.tasks (checked against the real sensors); a mission 7 answer with every drone in
  the same role becomes mission 8. Verified in the GCS: "i want to make my all drone search swarm
  geotagged and deliver payload" -> mission 8, 4 x search+geotag+drop, lanes for 4 drones (8 wp,
  ~10 min each), Upload asks the package count on all 4. Tests: planner
  test_each_drone_its_own_sensors_and_tasks; GCS test_llm_planner (3 new). Not flown yet.
- Copilot "HTTP Error 400" after a long chat: the request was 4127 tokens, the model's window 4096
  (system prompt with rules, two examples, every parameter and drone, plus the history). Window
  now 8192 (3.6 GB GPU; Gazebo window keeps running), the history is trimmed oldest-first to fit
  (latest question always kept, each message <= 1500 chars), an overflow is retried with the
  question alone, replies may be 1000 tokens and a cut-off reply says "send again" instead of a
  JSON error. Tests: HistoryTrimTests (2). Verified: 14-message chat without an error.
- Area split into squares (2026-11-02, "divide the area in 4 parts, square form"): planner
  coverage.partition_region(split='grid') cuts the area's extent (lane frame, heading respected)
  into a near-square grid (grid_shape: 4 -> 2 x 2, 6 -> 2 x 3, 3 -> 2 + 1), clips the lanes to
  each cell (inner edges give way by half the corridor), each search drone flies its own square;
  request split_grid 1 (default strips). GCS: "Area split between drones" dropdown (Strips /
  Squares) in every lane mission and in the Copilot card. Tests: test_four_drones_get_four_squares,
  test_strips_stay_the_default. Verified on the arena: 4 squares drawn.
- Copilot honesty and troubleshooting: the instructions list what it can and cannot do (no
  per-drone height/speed, no hand-drawn zone per drone, no other split shapes, no schedules, no
  PX4 settings, no upload/start) and it must say "I can't do that yet". Every message carries the
  GCS status (link, safety switch, per drone: connection, why Start is not allowed (Upload page
  blocker), last mission result, health/abort reason, battery, GNSS, camera, AI; unmet plan checks;
  last 12 notifications); problem questions (topic "troubleshoot", button "What's wrong?") are
  answered only from it, with the fix. The server also reads the operator's words (apply_intent):
  "square/grid/N parts/hisse/bhaag/divide" -> squares, and N parts with fewer search drones ->
  every drone searches (mission 8). Tests: IntentTests (2). Verified: "What's wrong?" -> Safety
  SAFE + trees not uploaded; per-drone height -> "I can't do that yet".
- Operator's mission 7 (mission 8, 4 squares, 20 m, 19 m lanes; checked at ~10 min, still running):
  - Camera not sweeping: correct - at 20 m the 65 deg camera sees 25.5 m across (12.7 m each side)
    and 19 m lanes need 10.5 m each side; trees have sweep_deg 0, pitch -90.
  - "PersonIncident failed (x17883)" warnings: normal behaviour reported as a failure. The reactive
    search ticks its person check ~50/s (IDLE -> RUNNING -> FAILURE when nobody is seen); the
    mission manager logged every RUNNING -> FAILURE as WARN and journaled every transition (44 MB
    in 6 min). events.expected_failures (conditions, fallback branches except the last, children
    of ForceSuccess/ForceFailure/Inverter): no WARN, and only their SUCCESS is journaled.
    Tests: test_quiet_failures.py (2). Takes effect at the next onboard start.
  - Camera window showed drones 1-3 "waiting for camera" although Gazebo published them (after the
    3D window was reopened): sim_cameras.py re-subscribes a drone whose images stop for 5 s while
    others arrive. Window restarted: all 4 at 8.4 fps.
  - Sim 2 geotagged 4, dropped 0: "Drop height 20.1 m outside 5.0..20.0 m" (planned at the top of
    the window). DropPayload / DropAtTarget now descend straight down to 0.5 m inside the window
    (up to 15 m above it), hover, then release; the resume climbs back. DropPayload tree timeout
    5 -> 30 s. Tests: DropHeightTests (2). Next onboard start.
- Known, not changed: AS2 go_to passes max_speed as a per-axis limit, so a diagonal leg flies up
  to 2.8 m/s at "2 m/s" (lanes along an axis fly 2.0). Transit and delivery legs are diagonal.

## 2026-11-01 (round 4): several packages per drone, set on the drone's control panel

User request: delivery drones carry several packages; set on the onboard computer's panel which
servo (channel) and how many drops each servo makes; AERIXIS uses it for the drops; the GCS
fetches each drone's payload set-up when it connects and plans with it; a delivery drone keeps
delivering until all its packages are dropped, then RTL.
- Drone control panel (aerixis/onboard_tools/onboard_web.py, onboard_links.py): new "Payload drop"
  card on the Drone page — servo rows (PX4 Offboard Actuator Set 1-6 + drops), live capacity,
  hold and release-end values, drop height window, "operator confirms loaded packages" and
  "overhead drop envelope verified" switches (both existed as settings without panel controls).
  New settings payload_servos ("set:drops,...") and payload_hold; validated on save (set 1..6,
  1..20 drops, no set twice, values -1..1). The single "Payload AUX" field is now the legacy
  fallback (payload_servos empty = aux_set with one drop). write_profile passes servos/hold to
  the payload adapter. Tested with the panel running locally on a throwaway settings folder.
- Payload adapter (payload_node.py): `servos` + `hold_value` parameters; ordered release steps
  servo by servo, a servo with N drops moving evenly from hold to release end; the operator's
  loaded `count` (<= capacity) gives one package ID per drop ("<id>#k"), each its own one-shot
  journal transaction; status reports capacity, loaded, remaining and the servo list.
  test_payload_slots.py (6 tests).
- Mission manager: stage accepts operator_payload.count (1..20) and writes it to
  <mission>.payload.json; the drone status sent to the GCS now includes the payload set-up
  (ros.links.payload: capacity, loaded, remaining, servos, truth, next).
- Mesh: peer frames carry the people this drone delivered to ('served', wire key 'd', last 3);
  peers keep them like geotags (30 min); AcquireTarget skips anyone served by a peer or by this
  drone. Reset at mission change / ground reconcile.
- Delivery tree: after each drop, ForceSuccess[KeepRunningUntilFailure[ deliver, PayloadAvailable,
  AcquireTarget (in the air, airborne_wait_s, default 120 s) ]] -> RTL, land. Ends when the
  packages are used up or nobody new is geotagged in time.
- GCS: role chips show each drone's package count from its own report ("Delivery · 3 pkgs",
  total on board); a drone reporting no servo defaults to search and cannot be a delivery
  drone; Upload asks "How many" packages are loaded (default = the drone's capacity, refused
  above it); new option "In the air, wait for the next person up to (s)". The simulation gives
  each drone servos 1:1,2:2 (3 packages; SIM_PAYLOAD_SERVOS to change).
- SITL 2+2 flights (3 packages each): search drones found 3 people; drone2 served two, drone3
  the third, waited in the air for someone new and returned; nobody served twice. Found and
  fixed on the way: (1) drops were counted across missions, so a reused package ID started at
  #2 — now counted per mission (payload_node.loaded_package) and an ID used in an earlier
  mission is refused; the Upload page suggests a fresh ID per load; (2) the ground wait of a
  delivery drone sat inside the flight safety gate, so a start-up data gap cancelled it before
  take-off — AcquireTarget on the ground now runs before the gate.
- Tests: runtime 223, planner 80, mission manager 18 passed.

## 2026-11-01 (round 4b): person at a lane end, camera-aware search sweep

User report (screenshot): a person right at the end of a lane, near the turn, was not geotagged.
Cause: the lane gate answered a person only once the drone was abeam; a person beyond the end
of the leg is never abeam (the drone turns first). Now a person past the lane end counts as at
the end (vision_ops.lane_gate; test).
User request: sweep the gimbal according to the camera field of view (detected automatically or
entered), so each lane covers only its own strip (e.g. 5 m lanes: 2.5 m each side).
- Planner trees.search_sweep(altitude, spacing, speed, hfov, vfov): straight down the camera
  sees altitude*tan(hfov/2) each side; if that covers spacing/2 (+10 %) the camera stays still,
  otherwise it swings sideways just far enough (narrow vfov across the lane) with a period that
  passes over every point within one footprint length. At 15 m a 65x42 deg camera already sees
  19 m across, so lanes up to ~17 m need no sweep. Too-wide lanes for the camera make the plan
  incomplete with a reason. The result lists cameras per drone. 5 new tests.
- SetGimbalSearch carries sweep_deg / sweep_period_s (new BT ports in as2_behavior_tree, C++;
  -1 = the drone's own default); the runtime applies them (test).
- Trackers report the camera field of view in vision/target (sim 65x42; real A8 bridge
  camera_hfov_deg/camera_vfov_deg parameters or the tracker's own value); the mission manager
  forwards it; the GCS uses each drone's report, or the manual "Camera horizontal/vertical field
  of view (0 = from the drone)" fields, and shows per drone after planning what the camera
  covers ("sweeps +/-21.5 deg every 10.2 s, sees 27.5 m across (each lane must see 25 m)").
- Delivery drone with nobody left to serve within delivery_wait_s now ends as a SUCCESS without
  taking off (Fallback[Inverter[AcquireTarget], flight]); before, it was reported FAILURE after
  waiting (SITL: only one person found, the other delivery drone took them).
- Tests: runtime 223, planner 80 passed; all 2+2 trees pass the drone's upload validation with
  the rebuilt registry (sweep ports).
- FIXED (found in SITL, also possible on a real drone): a take-off that failed on the ground ("no
  climb") followed by a recovery landing refused with "motion ownership unavailable: previous
  motion still active" left the drone ARMED on the ground. ManagedLand now waits MOTION_WAIT_S
  for the hand-back and then takes over (driver.abandon() forgets the cancelled goal, the land
  goal is sent; AERIXIS core lands from EMERGENCY and the land behaviour disarms after
  touchdown). Other operations still refuse a busy motion. test_land_takeover.py (2 tests);
  runtime suite 225 passed. Not reproduced live in SITL (needs the load stall); covered by test.

## 2026-11-01 (round 3): mission 7 "Search, geotag & deliver" — 2 search + 2 delivery drones

User request: two drones search and geotag; the geotags go over the mesh to the delivery drones,
which split the people between them automatically (if one takes person A the other takes
person B), fly there and drop a package.
- Runtime (vision_ops.py, engine.py): new operations
  AcquireTarget (on the ground; geotags heard over the mesh + own, minus anything within the
  claim radius of a peer's live or delivered claim; claims the nearest as 'T<x>_<y>' and keeps
  the claim TARGET_SETTLE_S = 3 s unchallenged; simultaneous claims are settled by the existing
  claim_wins rule — earlier claim, ties to the lower drone ID — and the loser takes the next
  person), FlyToTarget (velocity flight at mission height, separation hold as ApproachOverhead,
  fails TARGET_TAKEN if the claim is lost), DropAtTarget (overhead envelope, <= 1 m over the
  geotag, <= 0.4 m/s, drop-height window, confirmed payload; same one-shot payload journal and
  adapter as DropPayload; OverheadDropReady now also authorises DropAtTarget while steady over
  the target). A served target stays published as this drone's claim (VisionOps.delivered)
  after ReturnToLaunch clears the live claim, so the other delivery drone never serves it.
  AcquireTarget/FlyToTarget are long operations (<= 1800 s). test_delivery.py: 8 tests
  (wait for a geotag, nearest, skip a served person, simultaneous claim -> next person, fly,
  stop if taken, one drop and keep the claim, no drop off-target/without envelope); runtime
  suite 210 passed.
- C++ (as2_behavior_tree rescue_nodes.hpp): AcquireTarget, FlyToTarget, DropAtTarget registered
  (rebuilt; the installed registry has 118 nodes). The Pi image needs a rebuild before mission 7
  can run on real drones (older images reject these node types at upload).
- Planner: fleet entries may carry role 'search' | 'delivery'; delivery drones are left out of
  the lane split, get an empty route bundle (same format/manifest) and trees.delivery_mission:
  AcquireTarget on the ground -> Offboard, Arm, Takeoff -> PeersFresh -> Retry x3
  [FlyToTarget, DropAtTarget] -> RTL, land, disarm, inside the usual safety shell. Needs a
  custom coverage mission whose search drones geotag, and at least one search drone. Options
  delivery_wait_s (10-1800, default 1500) and delivery_speed (<= 3 m/s). 2 new planner tests;
  timeout test now also covers the delivery tree; planner suite 75 passed. All four trees of a
  2+2 plan pass the drone's own upload validation (as2_mission_manager.validation).
- GCS: mission 7 "Search, geotag & deliver" (auto planning, per-aircraft role chips Search /
  Delivery, default first half search, at least one of each); package confirmation at upload
  also for DropAtTarget trees; drop policy overhead. Verified in the browser with 4 drones.
- SITL flight (arena, 4 drones, 100 x 60 m box, 2 search + 2 delivery, operator-confirmed
  packages): search drones geotagged 4 people (0.49-0.61 m from the true positions). drone2
  waited 87 s, claimed the first geotag (human_014), took off, flew over it, released, returned
  and landed; drone3 waited for the second geotag (129 s), claimed THAT one (human_015, not the
  first), flew, released, returned, landed. One release per drone in its payload journal
  (T-44_-15 / kit_drone2, T-14_-30 / kit_drone3; state UNCERTAIN = command sent, no release
  sensor). All four missions SUCCESS in ~5.5 min. The other 2 people got no package (two
  delivery drones, one package each).

## 2026-11-01 (round 2): mission 6 "Search & orbit" — area only, auto planning, choose who orbits

User request: for orbit, no planning/waypoints — only give the area; the drones plan their own
path, lock a person and orbit; with several drones the GCS asks which drone(s) orbit.
- Planner (rescue_ws as2_rescue_planner/mission.py, vendored to custom_gcs): a fleet entry may
  carry its own `features` (custom missions only). Only what a drone does with a person may
  differ; mission type, camera, payload/drop, finish and emergency must equal the mission's
  (refused otherwise). The result lists `aircraft_features`. 3 new tests (only the chosen drone
  orbits, both keep searching; type/payload changes refused; needs template custom); planner
  suite 73 passed.
- Built from existing steps only (custom spec: coverage + geotag + orbit + resume): lanes with
  the round-1 behaviour, approach and geotag, OrbitTarget for the set radius/laps, release,
  rejoin the lane. No new BT node, so the current Pi image accepts it.
- GCS (page-plan.js, missions.js, gcs.css): mission 6 "Search & orbit" (auto, orbitChoice);
  "Which aircraft may orbit a person?" chips (remembered; one aircraft = it orbits); no Generate
  step — as soon as the area is set (file, drawn area or arena), the conditions are accepted
  and, with several aircraft, at least one orbit aircraft is ticked, it plans and assigns by
  itself; without a choice it highlights the chooser. Labels show "(orbits)". Verified in the
  browser with 4 simulated drones: asked first, then planned by itself on ticking Sim 2; only
  drone1's tree has OrbitTarget, all four geotag.
- SITL flight (arena, drone2 alone as orbit drone, 100 x 60 m box, radius 8 m, 1 lap): 4 people,
  each a short move (1.4-12 m), geotag, one orbit (~60 s), rejoin the lane where it left it;
  then RTL, land, mission SUCCESS. Geotags 0.21-0.37 m from the true people. Note: after the
  automatic ground reconcile the drone's current geotag list is empty (journal keeps them); the
  GCS keeps its own geotag history. Still open: 2-drone flights stop on the swarm freshness/
  separation gate when the laptop stalls (round 1 finding).

## 2026-11-01: Geotag & resume — stay on the lane, rejoin ahead, camera down with a side sweep

User report (screenshots): a person seen anywhere — even on the flight to the first waypoint, far
from the lane — made the drone leave the path diagonally, geotag, then fly back to the exact
point where it left. Wanted: follow the lane until the person is close, short move to them,
geotag, continue by the shortest way (no backtracking); gimbal straight down sweeping left and
right; notification bell showed the map instead of the list.
Runtime (aerixis/rescue_actions/as2_rescue_runtime):
- vision_ops.lane_gate(): while a coverage leg (SurveyWaypoint) is flown, a locked person is not
  a detection on the transit from take-off to the first lane, nor while they are more than
  approach_ahead_m (3 m) ahead along the lane; the lock is kept and the lane brings the aircraft
  abeam, so the response is a short sideways move. Watch/ScanArea and other ops are unchanged.
- engine.resume_ahead(): ResumeCoverage rejoins the interrupted leg abeam of the aircraft, or at
  the saved interruption point if that is further along — never backwards; chosen once per
  resume (the route check needs a fixed goal).
- Nadir side sweep (vision_ops.sweep): with a search pitch of -80..-90 and nobody locked, the
  runtime swings the gimbal across the lane (yaw +/-90, up to search_sweep_deg = 30 deg from
  vertical, period search_sweep_period_s = 8 s), rate-limited to 4 commands/s, using the
  existing set_attitude command that both the simulated and the real A8 tracker follow only
  while no person is selected. No tracker or BT-node change, so mission files stay valid on the
  current Pi image. New runtime parameters: search_sweep_deg, search_sweep_period_s,
  approach_ahead_m.
- First SITL check (2026-11-01) still showed one 53 m diagonal: a person locked on the transit
  stayed followed by the gimbal, and in the moment between the first leg ending and the next
  starting the gate did not apply. Now the gate covers the whole coverage (gaps between legs
  included), a person must be within respond_radius_m (15 m) of the aircraft, and a lock the
  gate rejects for good (transit, too far) is released so the camera sweeps again; a lock on a
  person ahead on the lane is kept.
- Tests: 8 new in test_vision_ops.py (entry transit, ahead/abeam, beside, watch not gated,
  between legs far/near, release of a far lock, sweep pattern and rate, no sweep while
  locked/forward), test_resume_coverage.py updated (rejoin abeam, never back); runtime suite
  202 passed.
- Landing time limit: the 600 s set on 2026-10-31 was REFUSED by the runtime (engine.submit:
  300 s for short operations, 1800 s for LONG_OPS) -> "Invalid operation timeout", landing step
  failed and the drone hovered at 16 m in SITL (landed with PX4 LAND). Now 300 s, accepted by
  the current Pi image too. New planner test checks every operation timeout of every built-in
  and custom tree against the runtime's limits (planner suite 70 passed).
- Mission manager: the behaviour-tree runner waits up to 15 s (AS2_BT_SERVICE_WAIT_MS) for an
  AERIXIS core service instead of 5 s; with 4 simulated drones set_offboard_mode took longer and
  a mission failed on the ground. 18 manager tests pass.
GCS (custom_gcs):
- page-plan.js: Geotag missions (built-in 3/4 and custom missions with geotag) have their own
  "Gimbal search pitch (-90 = straight down, sweeping sideways)" field, default -90,
  remembered apart from the -45 of track/orbit missions.
- gcs.css: .leaflet-container{isolation:isolate} — the map kept its layers (400-1000) to itself,
  so the notification and appearance panels (inside the top bar, z 20) draw above it; the
  notification panel fits narrow windows and stays clear of the toasts. Verified in the browser
  at 490 px and 1440 px wide.

## 2026-10-31 (later): take-off still failing — measured cause, GPU, CPU priority, landing limit

User: drones still fail to take off; use the GPU if the CPU is the limit; is there a bug that also
hits the real drone?
Measured (new diagnostics on every "readiness lost" line: IMU messages received in the last
second, age of the newest, longest runtime tick gap):
- At take-off the runtime ticked normally (longest gap 0.09 s) but got only 8 IMU messages/s.
  Probing the topics: PX4's own IMU output (sensor_measurements/imu) dropped to 0/s for whole
  seconds while averaging 73-79/s. PX4 SITL runs in lock-step with Gazebo; with 4 onboard stacks
  on all 16 cores (load 20-26) Gazebo is starved, PX4 freezes with it, no IMU -> "vibration_rms
  unknown" for > 2 s -> SafetyGate(VehicleHealthy) cancels the take-off. Simulation-only: a real
  FC is its own computer and keeps sending IMU.
- Gazebo rendered on the Intel iGPU (iris) while the RTX 4050 was idle (12 MiB used).
Changes:
- aerixis_gcs/simulation/aerixis_sim/px4_env.sh: NVIDIA PRIME render offload (GLX + EGL) when an
  NVIDIA GPU is present (AERIXIS_SIM_GPU=0 to disable). Verified: 3D window and server load the
  NVIDIA GL/EGL libraries, no iris; real-time factor 0.7-0.8 -> 0.83.
- launch/sim.sh + aerixis/onboard_tools/sitl_onboard.sh: each drone's onboard software (AS2 core +
  rescue launch, sim vision, mission manager, gateway) runs at nice 10 (ONBOARD_NICE); Gazebo,
  PX4, the DDS agent, FC guardian and radio hub keep normal priority.
- rescue runtime: readiness-lost lines carry the IMU/tick diagnostics (also useful on the Pi).
- Planner (rescue_ws + aerixis_gcs/vendor copy): ManagedLand time limit 120 s (30 s default in the
  simple tree) -> 600 s (LAND_TIMEOUT_S). At the limit the landing was cancelled in mid-air and the
  drone held position low; a real landing failure still ends at once. 69 planner tests pass.
Bugs that also affect the real drone (all fixed this session): EMERGENCY dead-end after an aborted
take-off (as2_core), AS2 not resetting when PX4 refuses to arm (as2_platform_pixhawk), Return-to-
launch failing on the launch spot (runtime), landing cancelled by its time limit (planner). The Pi
image needs a rebuild to get them.

## 2026-10-31 (later): why all 4 simulated drones aborted at take-off, and why Reconcile failed

User report: every drone aborted the mission and Reconcile did not work. Found in the mission
event logs, the onboard logs and PX4 (arena, 4 drones, whole-arena Geotag & resume, 15:59):
1. Trigger: Gazebo freezes ~1 s at a time under this laptop's load (4 complete onboard stacks +
   Gazebo, load 15-21 on 16 cores, real-time factor 0.7-0.8). Every drone's IMU stops at the same
   instant; the runtime's vibration estimate (>= 10 IMU samples in the last second) became
   "unknown", VehicleHealthy dropped for ~40 ms, and the tree's SafetyGate(VehicleHealthy)
   cancelled the take-off (drone0, drone3). drone1: PX4 left OFFBOARD (offboard-loss failsafe ->
   RTL) during the same stall; drone2: no climb 20 s after take-off. Battery was 100 % (SITL drain
   off); PX4's "battery warning" tone is only its generic failsafe sound.
2. The cancelled take-off made TakeoffBehavior send EMERGENCY, and AS2's platform state machine had
   no transition out of EMERGENCY: ManagedLand failed ("EMERGENCY -> LAND"), the drones stayed
   ARMED on the ground in OFFBOARD, and a PX4 disarm still left AS2 in EMERGENCY. Reconcile requires
   a disarmed aircraft in DISARMED/LANDED, so it was refused. This also applies to a real drone.
Fixes:
- as2_core platform_state_machine.cpp: EMERGENCY -[LAND]-> LANDING and EMERGENCY -[DISARM]->
  DISARMED (safe exits only; TAKE_OFF/TOOK_OFF/ARM from EMERGENCY still refused). New gtest
  EmergencyExitsToSafeStates; all 5 state-machine tests pass. as2_core is a static library:
  as2_platform_pixhawk rebuilt (the Pi image needs a rebuild to get it on the real drone).
- rescue runtime: vibration_estimate() keeps the last estimate for VIBRATION_HOLD_S = 2 s through
  an IMU gap (tilt and body rates still checked on every sample); test_vibration_hold.py (5 tests);
  runtime suite 195 passed.
- launch/sim.sh onboard: restart every drone's onboard software with PX4/Gazebo running.
- Recovery of the stuck run: the 4 PX4s were disarmed in SITL (commander disarm -f, on the ground),
  onboard restarted, and all 4 reconciled from the GCS (lockout cleared, can_start true).
- Second round (same session), after re-flying 4 drones over a 3.05 ha drawn area:
  - rescue runtime ReturnToLaunch: an ARMED drone still on its launch spot (< 1 m above and < 3 m
    from home, take-off aborted) now succeeds without flying, so the recovery's landing runs;
    before, "GoTo to launch position failed" skipped the landing and left it armed. 2 new tests;
    runtime suite 193 passed.
  - as2_platform_pixhawk: PX4 disarmed for 3 s while AS2 still says LANDED/TAKING_OFF/FLYING/
    EMERGENCY -> walk AS2 to DISARMED (PX4 refused the arm, so there was no armed->disarmed edge).
  - Verified: after the flight, two drones stuck in EMERGENCY were landed with PX4 LAND and went
    EMERGENCY -> DISARMED by themselves; all 4 reconciled from the GCS.
  - Result of the 4-drone re-flight: drone1 flew the whole mission (1 geotag, 0.09 m from the
    true person) and landed; drones 2 and 3 took off, held their person approach 60 s because a
    neighbour was inside the separation margin (10 m + both GPS sigmas + speeds x message age;
    late swarm messages under load make it > the 20 m between take-off spots), gave up, returned,
    and their landing was cancelled at its 120 s limit while still 1.4 m / 4.5 m up (EMERGENCY
    hover). drone0: PX4 refused to arm (its DDS link dropped and reconnected under load).
  Still open: (a) a ManagedLand timeout cancels the landing and leaves the drone hovering low (also
  a real-drone risk); (b) landing from ~20 m took > 120 s on the loaded laptop; (c) 4 drones are
  more than this laptop runs reliably; 1-2 drones did not show these problems; (d) take-off spots
  20 m apart are tight for the swarm margin under load. The Pi image needs a rebuild for the core,
  platform and runtime fixes to reach the real drone.

## 2026-10-31 (later): draw the search area on the Plan map (no KML file needed)

User request: a toggle on the map to draw the mission polygon point by point instead of always
loading a KML file, for Simulation (arena) and real-drone missions alike.
- aerixis_gcs/frontend/shared/ui/js/areadraw.js (new): click to add corners, drag to move, drag a midpoint to
  insert, right-click to remove, finish on the first corner / double-click / Enter, Esc stops,
  Ctrl+Z undoes. Live corner count, area and perimeter; a crossing outline is refused; under
  100 m² is refused; in Simulation, corners outside the arena give a warning. The drawing is kept
  in the browser (prefs drawnArea) across reloads.
- Plan page: "Draw area on map" switch under the map plus a "Draw area" button on the map; "Use as
  search area" turns the polygon into a normal KML (same format as a loaded file, single outer
  ring, no holes) and previews the plan; "Save .kml" saves it as a file. Loading a KML file and
  "Use arena as search area" are unchanged.
- Verified in the GCS (Simulation, 2 drones): 5-corner area of 3.05 ha drawn in the arena,
  finished on the first corner, plan preview generated lanes for every drone. Not flown yet.
- Not covered: no-fly zones / holes cannot be drawn (load a KML file for those).

## 2026-10-31 (later): one-click loading, Add drone into the same arena, separate 3D window

User request: clicking Simulation shows only a loading window (no setup), Gazebo opens, an
Add drone button adds drones one by one into the same running arena and Gazebo window, no
error pop-ups while it starts.
- Loading window (aerixis_gcs/frontend/shared/ui/js/simoverlay.js): stages only; Ready view has 3D window,
  Add drone (< 4), Close, Go to Plan. A failed add says "The drone was not added" with the
  launcher output; Retry finishes that drone instead of restarting the simulation.
- launch/sim.sh: `add` (add_px4.sh spawns PX4 instance N into the running world on fixed take-off
  slot N of (-10,-10), (10,-10), (-10,10), (10,10), then restarts sitl-onboard for N+1 drones);
  `gui` (gazebo_gui.sh: `gz sim -g` as its own process, closing it no longer stops anything).
  px4_env.sh holds the shared PX4/Gazebo environment and spawn_px4.
- Fixed: the PX4 port check used `ss | grep -q` under pipefail and reported an open port as closed
  ("drone2 PX4 did not start"); now `grep -c`. An add that stopped half-way (PX4 running, onboard
  not restarted) is resumed by the next add/Retry without spawning another PX4.
- Fixed: sim_control.status() turned a failed add back into "running" (the window then showed
  "Starting…" forever); a failure now stays visible until the next start/add/stop.
- GCS toasts muted while the simulation starts/adds/stops and 45 s after (alerts.js simSettling).
- Verified in SITL: start 1 drone -> Add -> 2 -> Add -> 3 (after the fix, resumed), all three
  answering on UDP 14555, one Gazebo server and one 3D window. 4 drones not re-tested (laptop load).

## 2026-10-31: rescue arena simulation (PX4 SITL), drone camera window, arena on the GCS maps

User request: test every mission in the user's 300 x 300 m rescue arena (aerixis_gcs/simulation/
rescue_arena_300: 50 people, 180 trees, generator with a GPS origin), placed at a chosen map
location, with geotags checked in the arena, and every drone's camera in a separate window that
opens from the GCS Simulation mode. Tooling: aerixis_gcs/simulation/aerixis_sim (README.md there).
- prepare_arena.py: arena regenerated at the chosen origin in ~/.local/share/aerixis/arena/<lat>_<lon>
  (originals untouched); spawns in the 19 m central clearing, 20 m apart, >= 4 m from canopies
  (1-4 drones); sim_info.json (home, spawns, persons, world).
- models/x500_a8 (+ gimbal_a8): PX4 x500 + its gimbal camera with an A8-like 65 deg, 640x360, 15 Hz
  camera; PX4 flies it as airframe 4001; gimbal joints driven from outside (pitch: negative = down;
  yaw: positive = right, same as the tracker).
- arena_px4.sh: Gazebo Harmonic with the arena world (+3D window unless GZ_GUI=0), then PX4 1.16
  per drone in standalone mode (PX4_SIM_MODEL=gz_x500_a8, PX4_GZ_MODELS=aerixis_sim/models).
  px4_sitl/run_px4_sitl.sh now keeps caller PX4_GZ_MODELS/WORLDS (default unchanged).
  PX4 1.16 has no SIM_GZ_HOME_* (px4-rc.as2 errors are harmless): GPS comes from the world origin.
- sim_cameras.py: one OpenCV window (grid) with every drone camera (gz-transport13 Python), lock
  state/label/distance/gimbal overlay and the tracker's target cross; publishes the simulated
  tracker's gimbal yaw/pitch to the Gazebo joints. GTK reports WND_PROP_VISIBLE=-1: close is
  detected with WND_PROP_AUTOSIZE. --snapshot FILE for tests.
- a8_sim_vision: persons_frame:=arena + spawn_xy + gz_world/gz_model: camera geometry from the
  drone's TRUE Gazebo pose with arena-frame persons (a real camera sees the true world); the rescue
  stack geotags from its own estimate. Fallback without Gazebo: persons converted to the earth frame
  from the pose on the ground before the first take-off (the estimator's local origin is not at
  the spawn and jumped 4-25 m while settling; drones do not share one origin). Tests:
  aerixis/camera_tracking/as2_a8_tracker/test/test_sim_arena.py (13 package tests pass).
- PX4 estimated heading 6-7 deg off the true heading in this world (generic world magnetic field vs
  WMM declination; EKF2_MAG_DECL changed live had no effect): simulation artefact, documented.
- launch/sim.sh start N --arena --home LAT,LON[,ALT] [--no-3d] [--no-cameras]; `cameras`; stop
  closes the window; arena runs on ROS_DOMAIN_ID 37 (a Pi on the same Wi-Fi publishes /drone0 on 0).
  sitl_onboard.sh: SIM_INFO -> arena persons/spawn/Gazebo names per drone; home values always
  floats (gateway crashed on home_altitude 488 as an integer).
- GCS: sim_control.py + /api/sim/{status,arena,start,stop,cameras} (localhost only); Connect ->
  Simulation shows the Simulation arena panel (drones, location from map centre / my location /
  typed, 3D and camera windows, Start/Stop/Camera window, status, launcher output with tokens
  hidden); clicking Simulation while it runs opens the camera window; link opened when ready.
  Separate aircraft lists: /api/fleet/use (fleet_sim.json in Simulation, fleet.json in Field; only
  the laptop may switch to the simulation list; refused while a drone executes) - the real drone0
  token stays. "Add simulated drones" (user asked, 2026-10-31): /api/sim/pair reads
  `launch/sim.sh pairing` on the laptop and writes those drones (up to the started count) into the
  SIMULATION list only (refused in Field mode / from other hosts); tokens never reach the browser;
  opens the link if closed. Field operation still never reads onboard files.
  Closing (user asked how): camera window X did nothing (cv2.imshow re-created the closed window;
  the closed check now runs before drawing); q/Esc; the window closes itself when the Gazebo world
  is gone; the GCS stops leftovers (onboard stacks, camera window) when PX4+Gazebo ended because
  the Gazebo window was closed; INT/TERM exit quietly (handler set after rclpy.init).
  One-click Simulation (user, 2026-10-31): clicking Simulation (SITL) starts the arena at once
  (saved drone count + location, else map centre / GCS location); when ready the page pairs the
  simulated drones (sim list; extra drones from a bigger run removed) and opens UDP 14555 - it also
  corrects a link left on 14550 (PX4's own heartbeat made it look healthy). No ID/token form and the
  UDP fields fold away in Simulation. Camera window opens only when a camera mission starts
  (Upload & start; usesCamera from the mission: not Swarm coverage). Connect cards no longer
  stretch (align-items:start) and the arena panel fields no longer overflow.
  Simulation and Field fully separated (user, 2026-10-31: in Field mode the GCS showed the simulated
  drone's heartbeat as "Telemetry radio connected" because the UDP sim link stayed open; the server
  also always listens on 14551, where the simulated gateways send). MavlinkBridge.set_mode (called by
  /api/fleet/use, i.e. a mode click): Field closes a loopback UDP link, refuses new ones ("Field mode:
  a link to the simulation on this laptop is not allowed") and drops local diagnostics (only the
  simulation sends them); Simulation closes and refuses the serial radio. state.link_mode tells the
  pages; a page that loads adopts the server's mode and only a click changes it (an old tab saved in
  Simulation can no longer close the field radio link); start_field.sh sets Field mode before it
  opens the radio. A Simulation page stops auto-linking while the server is in Field mode.
  Simulation start window (user, 2026-10-31: "still unable to add drone, simulation not open"):
  Simulation (SITL) opens web/ui/js/simoverlay.js over the blurred GCS: setup (1-4 drones, arena
  centre pre-filled: typed -> laptop location -> map centre -> arena default, so Start never fails
  silently - before, no location meant only a toast), then live stages from /api/sim/status
  progress (arena, Gazebo, PX4 k/N, onboard, drones added, link + all answering), ready summary
  with Go to Plan, failure view with launcher output and Retry. Tested from Field mode: 1 drone at
  the map centre ready, paired and answering with no typing. Maps: arena outline + 50 ground-truth people; geotag tooltip/popup "x m from
  human_NNN". Plan: "Use arena as search area" (arena inset 10 m as KML).
- Verified: arena + PX4 ready for take-off; GPS = chosen home exactly; camera frames; gimbal sync;
  2 drones from the GCS Start button (ready in ~3 min); camera window open; both trackers locked
  with the cross on the rendered person; both drones paired in the sim list and flying a
  human_geotag_resume mission in a 120 x 80 m box (4 people).
- Result (2 drones, 15 m, 2 m/s, GCS API = Plan/Upload/Start): all 4 people geotagged overhead
  (gimbal -86 deg, 14.9 m): 0.02 / 0.11 / 0.11 / 0.11 m from ground truth (reported +-1.0 m), both
  drones back and landed after 561 s. Geotags are in the track log (as2-rescue-logs/track-*.jsonl,
  event geotag_overhead); the GCS status list is cleared by the post-flight reset.

## 2026-10-26: NanoTrack speed-up attempt (goal: 25 fps gimbal updates while locked)

While a person is locked the tracker runs ~13 fps: Track step 51-72 ms, of which NanoTrack (OpenCV
DNN, cores 0-1) 36-65 ms, and the Pi is 94-98 % busy (camera+AI ~1.4 cores, AS2 C++ ~0.9, rescue
Python ~1.5). Bench under that load (one update = backbone + head): OpenCV DNN 2 thr 43 ms;
onnxruntime 1 thr 31 ms; ncnn fp32 1 thr ~25 ms; ncnn fp16 1 thr 15 ms; every 2-thread variant
much worse (saturated cores); cores 2-3 slower (Hailo worker at nice -7 lives there).
Built `tracker/src/nano_ncnn.py`: line-by-line port of OpenCV 4.10 tracker_nano.cpp (quirks kept:
scale penalty uses sizeCal(targetPos), search = 2x template, int box) on the same models converted
with pnnx (`tracker/model/nano/*.ncnn.*`). fp32: identical boxes and scores to cv2.TrackerNano on
4 real clips x 239 frames (median 0 px); fp16 (all or backbone only) drifts 70-380 px -> not used.
Live result (user walking, 2 min): Nano 51 -> 44 ms, tracker 12.7 -> 13.2 fps only (CPU
saturated), and the 50 Hz gimbal loop fell 45 -> 33 Hz because the ncnn Python binding holds the
GIL during inference (1 ms thread worst gap 9.6 ms vs 3.1 ms with OpenCV). So the default stays
OpenCV; ncnn is opt-in (A8_NANO_BACKEND=ncnn), meant for a separate process. Tests:
tracker/tests/test_nano_ncnn.py (parity + opt-in), 71 tracker tests pass. Pi back on TrackerNano.
25 fps while locked needs CPU, not a faster engine in this process: options are NanoTrack on the
Hailo HAT (needs the Dataflow Compiler), NanoTrack in its own process (ncnn, no GIL), or less load
from the rescue Python layer.
Plan chosen: NanoTrack on the HAT, see `docs/HAILO_NANOTRACK_PLAN.md` (after the Dataflow Compiler
and the single-context YOLO26n detector; the image has no HailoRT multi-process service, so it runs
in the detector worker process).

## 2026-10-26: gimbal speed setting for fast movers (panel: Camera & AI -> Gimbal speed)

Problem (user): a person moving a little fast leaves the frame centre. Causes found: the tracker
caps SIYI speed at 35 of 100 units with gentle gains (kp 20/16: at half-way to the frame edge it
asks ~30 units; the log showed yaw=35, i.e. at the cap, while following), and dualtrack2 hands the
gimbal a target velocity of (0,0), so the controller's forward prediction never acted.
Change: setting `gimbal_speed` (onboard_links DEFAULTS, AS2_GIMBAL_SPEED override, panel segment
Smooth/Fast/Max, saved with "Save & restart camera") -> a8_tracker.launch.py `gimbal_speed` ->
tracker_process `--gimbal-speed` -> GIMBAL_PROFILES:
| profile | SIYI cap | kp yaw/pitch | look-ahead |
|---|---|---|---|
| normal (Smooth, default) | 35 | 20/16 | 0 (original behaviour) |
| fast | 70 | 30/24 | 0.15 s |
| max | 100 | 40/32 | 0.20 s |
Look-ahead (hybrid_tracker `--lead-s`): the controller measures the locked target's image speed
from successive observations (smoothed, reset on a new target or a >0.3 s gap) and aims at
position + speed x (time since observation + look-ahead). Tests: tracker/tests/test_gimbal_lead.py
(65 tracker tests + 10 package tests pass). Hot-patched into the Pi container; profile values are a
first guess until bench-tuned.
Gimbal fault found during the bench test: the A8 mini stopped obeying motion commands (stuck at
yaw -25, pitch +13; centre ACKed but no movement; attitude replies fine) already before the speed
test, so the tracker's startup centring fails and the camera link restarts. Needs a camera power
cycle / check that nothing blocks the gimbal. Deg/s per SIYI unit not measured yet.
After the user's power cycle (16:01 UTC) the gimbal still reported yaw -25.2 / pitch +13.1 (unchanged),
ignored centre and speed commands and stopped answering attitude queries after a speed command,
and the user describes it as moving freely by hand: the gimbal motors are not powered/holding.
Camera set to Preview meanwhile (video + detection work, no gimbal commands). To check: camera
supply voltage/current, the A8 self-centring at power-up, connector to the gimbal.
**Fixed by the user (camera power); measured and tested 16:00-16:20 UTC:**
- A8 mini yaw speed = ~0.72 deg/s per SIYI unit, linear: 35 -> 25, 50 -> 36, 70 -> 50, 100 -> 71 deg/s;
  ~0.2 s to reach speed; attitude replies 20-43 ms (bench sweep, camera in Preview).
- Live, user walking side to side, 2 min each (scratchpad cap_track.py on drone0/vision/frame):
| | Smooth (old) | Fast | Fast + camera-motion compensation |
|---|---|---|---|
| median abs(err_x) (1 = frame edge) | 0.24 | 0.10 | 0.14 |
| within 0.25 of centre | 52 % | 72 % | 77 % |
| p90 abs(err_x) | 0.46 | 0.37 | 0.31 |
| max gimbal command | 35 (at cap) | 70 (cap hit twice) | 70 (cap hit once) |
| OC-SORT ID changes / "identity in doubt" releases | 1 / 0 | 11 / 5 | 1 / 0 |
| frames in COAST (gimbal stopped) | 317 | 353 | 32 |
| hunting (err sign flips) | 0 | 1 | 1 |
- Why Fast alone lost the lock: OC-SORT predicts with a still camera; a fast gimbal turn moves every
  box sideways and the person's small box (~15 px wide) lost its match -> new IDs -> identity
  doubt -> movement stopped -> release. Fix (dual_tracking.py): before each OC-SORT update the
  whole-image shift since the previous detector frame is measured by phase correlation on a
  160x90 grey copy (1.5 ms on the Pi under load; ignored when the correlation is weak) and every
  track (Kalman state, observations, frozen copy; shared arrays moved once) is moved by it.
  `camera_motion=True` by default. Tests: tracker/tests/test_camera_motion.py (69 tracker tests pass).
- Pi now runs Track + Fast (panel setting) with the compensation (hot-patched; code default stays
  Smooth). Remaining limit: while locked NanoTrack costs 35-57 ms per frame on CPU cores 0-1, so
  the tracker updates the gimbal at ~13-17 fps, not 25.

## 2026-10-26: Hailo-8L AI HAT (13 TOPS) running detection on the Pi 5

Host (Ubuntu 24.04, kernel 6.8.0-1065-raspi): `docker/raspberrypi5/install_hailo_pi.sh` builds
Hailo's open-source PCIe driver v4.24.0 (hailort-drivers, 4.x = Hailo-8/8L line; 5.x is for
Hailo-10/15), installs firmware 4.24.0 + udev rule, loads hailo_pci at boot, writes the /dev/hailo0
major (510) to docker/raspberrypi5/.env (HAILO_MAJOR, used by compose), builds HailoRT 4.24.0 +
hailortcli. Fixes "dpkg was interrupted" first. Chip: Device Architecture HAILO8L.
Image: new `hailo` build stage (HailoRT 4.24.0 + hailo_platform wheel for Python 3.10, netifaces
wheel) copied into the runtime; tracker venv has hailo_platform; compose allows
`c ${HAILO_MAJOR:-510}:* rmw`. Tracker: detector_models.HailoDetector (InferVStreams, UINT8 RGB in,
FLOAT32 out; on-chip NMS-by-class converted by hailo_nms_to_yolo into the common decode, so class
filter, person size rules and lock logic are unchanged). Tests: tests/test_hailo_decode.py (62 pass).
Model: Hailo Model Zoo v2.18.0 hailo8l/yolov8s.hef (COCO 80, on-chip NMS, 3 contexts; AGPL like
the other YOLO models) in /data/models/objects80-yolov8s-hailo8l-640x640 (sha256 17270a35...).
hailortcli run: ~52.8 FPS (pipelined). One frame at a time (tracker): ~40-45 ms (3 contexts reload
each frame; the link is already PCIe Gen 3 x1, 8 GT/s, see below).
Live on the Pi (camera + FC up, person-only classes and lock):
| | CPU NCNN person-n512-320x192 | Hailo yolov8s 640x640 |
|---|---|---|
| detection median / p90 | 77 / 88 ms (~13/s) | 40 / 50 ms (~25/s, every camera frame) |
| Pi CPU idle | 1 % | 24 % (~0.9 core freed) |
Locked a person (score 0.72), gimbal followed. Panel note: the HEF speed estimate is a CPU formula
(showed 8.2 Hz, locked); a real benchmark (panel) unlocks it (15.9 Hz single-frame bench under load).
Rollback images on the Pi: pi5-cpu (previous), pi5-prev (older).
PCIe check (2026-10-26): Ubuntu's 6.8 raspi kernel already brings the HAT link up at 8 GT/s x1
(Gen 3) at boot (sysfs current_link_speed, kernel log "link up, 8.0 GT/s PCIe x1"); no
dtparam=pciex1_gen=3 is needed (config.txt left unchanged). Re-measured live: detection median
42 ms, p90 48 ms (~24/s), HAT call inside the tracker median 33 ms, tracker 24.3 fps, CPU idle
20 %, 2.4 GHz, throttled=0x0. The remaining per-frame time is the 3-context yolov8s on the 8L,
not the link; detection already keeps up with the 25 fps camera.
Next: the
user's own 640 person model via the Hailo Dataflow Compiler (needs a Hailo Developer Zone account,
YOLOv8/YOLO11 preferred over YOLO26, 300-500 calibration images).

## 2026-10-25: Pi image built on the laptop and deployed; measured before/after

Laptop cross-build for the Pi 5: docker-buildx 0.30.1 + qemu-user-static (binfmt, flags PF) on
Ubuntu 22.04 (docker.io 29.1.3). `docker buildx build --platform linux/arm64 -f
docker/raspberrypi5/Dockerfile.onboard --build-arg MAKE_JOBS=4 --build-arg COLCON_WORKERS=3 -t
as2-rescue-onboard:pi5-laptop --load .` (new ARG COLCON_WORKERS, default 1 = Pi behaviour):
~70 min from scratch, exit 0. Shipped with `docker save | gzip -1 | ssh pi 'gunzip | docker load'`
(~1.6 MB/s over the phone hotspot, ~12 min), retagged pi5, old image kept as pi5-prev
(rollback: docker tag as2-rescue-onboard:pi5-prev as2-rescue-onboard:pi5 && docker compose up -d
--force-recreate onboard). compose now has cap_add SYS_NICE.

On the Pi (tracking live, disarmed, 2.4 GHz, no undervoltage during the runs):
- before (old image): 3.94 cores busy; detection median 142 ms, p90 257 ms (~7/s); ~18 fps;
  video stalls every ~35-40 s with H.265 (none since H.264).
- 2 detector threads: detection worse (median 177 ms, p90 590 ms; NCNN threads spin-wait on
  each other on busy cores; detector 67 % CPU). Default changed back to 1 thread.
- **1 thread + raised priority (nice -7 detector, -2 tracker): detection median 71 ms (~14/s,
  above the 10/s needed at 5 m/s), p90 86 ms, tracker 25 fps (full camera rate), 0 stalls.**
  CPU still ~100 % busy (freed time is used); rescue Python layer measured 1.32-1.70 cores
  depending on contention, AS2 C++ core 0.79-1.01.
- All links running, FC connected, tracker locked a person and the gimbal followed.
- Pi: model_library.py (1-thread default) hot-patched; source updated (next build bakes it in).

## 2026-10-25: Where the Pi's CPU goes with tracking live, and the no-feature-loss optimisations

30 s per-process measurement on the Pi (tracking live, no mission, before this change): 3.97 of 4
cores. Camera + AI ~1.07 (tracker 63 %, detector 28 %, bridge 16 %); AS2 C++ core ~0.96 (PX4
platform 21 %, estimator 13 %, controller 11 %, 4 behaviours 27 %, XRCE agent 10 %, rate gate 15 %);
rescue Python layer ~1.9 (runtime 42 %, gateway 29 %, geolocator 16 %, swarm 15 %, delivery 15 %,
manager 14 %, guardian 13 %, route 13 %, logger 13 %, surface 9 %, payload 6 %). The panel's "AS2"
figure counts everything ROS (rescue layer and camera bridge too), measured over 0.5 s.
Why the idle Python nodes cost 9-16 % each: ROS 2 Humble's Python executor cost per message, fed
by camera topics at 23 Hz and pose at 25 Hz into nodes whose own loops run at 5-10 Hz.

Changes (nothing removed, no node or topic dropped, the brain keeps full rate):
- Camera bridge: vision/frame every frame (the runtime's input); vision/target, gimbal/state and
  perception/tracks at most 10 Hz (param aux_topics_hz) and at once on any lock change.
  Test: test_vision.test_side_topics_are_limited_but_frames_and_lock_changes_are_not.
- Track logger reads vision/frame through the rate gate at 10 Hz (records changes).
- Swarm agent, delivery zone, route: pose/twist at 12.5 Hz (keep-latest for their 5-10 Hz loops;
  <= 80 ms old against their 0.5 s freshness limits). The runtime keeps 25 Hz pose/twist, 50 Hz IMU.
- Detector: nice -5 in its own process (tracker loop nice -2) via compose cap_add SYS_NICE; at
  least 2 NCNN threads on a 4-core board (it owns cores 2-3).
- Not done (would remove something): dropping parameter services from nodes (ros2 param get/set
  for debugging), lowering the gateway's DroneInterface spin rate, merging nodes into one process.

## 2026-10-25: A8 camera bring-up on the Pi: video reader fix, gimbal/power finding

Camera came up at 192.168.144.25 (MAC 7c:ea:68:xx:xx:xx); RTSP main.264 = H.265 1280x720.
- Camera + network are fine when the camera is up: a standalone reader with the tracker's own
  settings gets 25.0 fps for 60 s with no gaps, also with gimbal command load. HEVC decode costs
  ~45 % of one Pi 5 core. The person model still benchmarks 43 Hz.
- **Bug fixed: tracker video froze for good.** The tracker ran ~20 fps for ~30 s, then
  cap.read() blocked forever (py-spy: grabber thread stuck at hybrid_tracker.py:808; eth0 traffic
  fell to the FC's ~540 kbit/s). Reproduced: the A8 stops a session whose reader falls behind 25
  fps (~40 s at 17.5 fps), and a camera reboot kills it silently; with no timeout the reader never
  noticed. hybrid_tracker.open_rtsp(): OpenCV open timeout 5 s, read timeout 2 s -> the grabber
  logs "stalled > 2000 ms (reconnect #n)" and reconnects. Test: tests/test_rtsp_timeout.py
  (59 tracker tests pass). Live on the Pi: a stall was caught in 2 s and video resumed by itself
  when the camera returned. Hot-patched into the container; source synced (next image build).
- After the camera power fix (16:4x): gimbal centred, start-up check passed, tracking running
  (~4300 frames, preview shows person detection). Tracking latency high: detection 130-260 ms in
  the tracker vs 23 ms benchmarked, CPU 99 %, GCS "Telemetry link lost". Cause: Pi 5 undervoltage,
  79 kernel "Undervoltage detected!" events since boot, EXT5V 4.80 V; the firmware drops the CPU
  to 1.0-2.1 GHz (seen at 1.0 GHz) -> everything up to 2.4x slower. With a steady 5.1 V supply
  the Pi has headroom (53 % idle measured between sags). Needs: official 27 W supply or 5 V/5 A
  BEC set to 5.1-5.2 V with short thick wires; camera on its own supply.
- **3 s video latency explained and fixed (camera setting):** the A8 main stream was H.265
  1280x720 1570 kbps. Alone, the Pi decodes it at 25 fps (~47 % of a core); inside the tracker
  (decode pinned to cores 0-1 with the tracker loop and floating AS2 processes, plus undervoltage
  clock drops) it fell to ~10-22 fps, frames queued in the TCP buffer (seconds of delay) until the
  camera cut the session every ~35-40 s (31 auto-reconnects in the old run). Switched the main
  stream to H.264 1280x720 1570 kbps over SIYI cmd 0x21 (ack 01, reversible with codec 2; recording
  stream untouched): decode 28 % of a core; new run 0 stalls in 3+ min, ~18 fps processed.
  (The stream's timestamps tick at 30 fps while it delivers 25: a PTS-vs-wall "lag" is misleading.)
- **Still limited: CPU is full with everything on** (0 % idle): tracker process ~1 core (decode +
  loop; overlay + JPEG preview only while someone watches), detector 1 thread on cores 2-3 gets
  ~25 % because AS2 Python nodes share those cores (detection median 142 ms, p90 257 ms ~ 7 Hz,
  below the 10 Hz wanted at 5 m/s); AS2 grew to ~2.9 cores with the camera on because the bridge
  publishes vision/frame, perception/tracks, vision/target and gimbal/state at 23 Hz each to
  several Python nodes. Next options: gate those camera topics for the Python nodes, give the
  detector priority/2 threads, fix the power; or a Hailo-8L AI HAT to take detection off the CPU.
- **Hardware, not software (open):** the camera dropped off the network for ~60 s at a time
  (reboot), and the gimbal ACKs the centre command (01) but does not move (yaw stays -25 deg,
  stable). The tracker's start-up check (centre ACK + |yaw|,|pitch| <= 3 deg, steady) therefore
  refuses to start tracking, by design. Earlier the same check passed (yaw -1.5 deg). Points at
  the camera power supply (motors draw the current; a sagging supply resets the camera) or a
  blocked yaw axis. Fix the supply/wiring; the camera link retries every 60 s and starts by itself.

## 2026-10-25: One-command field start (start_field.sh)

`launch/start_field.sh` on the GCS laptop: finds the Pi (saved IP, else scans for its panel on port
8090; or PI_IP=...), runs `docker compose up -d onboard` on it over SSH (the service also starts by
itself at boot), starts the GCS on 0.0.0.0:8765 (phones on the same Wi-Fi) and opens the telemetry
radio at 57600 once the *new* GCS server answers (first run opened it on the old server just before
it was replaced; fixed). Ctrl+C stops the GCS; the Pi keeps running. Never arms or flies.
Camera at that time: answered ARP once (MAC 00:30:1b:xx:xx:xx) then nothing for 60 s on
192.168.144.0/24 or 192.168.10.0/24: power or cable, not software. The camera link retries by itself.

## 2026-10-25: Full bench health check on the Pi (new image, real FC, disarmed)

Working: all links (FC Ethernet/UDP 8888, guardian, AERIXIS core, mission manager, radio gateway,
web panel); FC connected; flight modes from the GCS; mission upload over the radio (VALIDATED);
AI avoidance ON/OFF from the GCS reaches the runtime in ~1 s ("brain" mode, off by default);
camera AI: active model person-n512-320x192 benchmarks 43.2 Hz on the Pi CPU (need 10 Hz at 5 m/s).
With AS2 down to ~1.4 cores, person-n512-512x288 now benchmarks 14.2 Hz and is unlocked; 640/960
models (2.7-8.1 Hz) stay locked. CPU idle ~59 %.
Not working / bench only: A8 camera not answering at 192.168.144.25 (cable/power) so no live
tracking; no GPS fix indoors (position/home invalid, preflight fails); battery from PX4 flags only
(no battery sensing on the bench); PX4 falls back from OFFBOARD to POSCTL when disarmed and idle.

## 2026-10-25: Flight mode buttons in the GCS (Offboard / Position / Altitude / RTL / Land)

The new GCS had no way to change the FC mode, and the onboard gateway could not do it either:
DO_SET_MODE for POSCTL/ALTCTL called AS2's manual(), which never changed PX4's mode, and its
heartbeat always said OFFBOARD or POSCTL (so LOITER etc. were never shown).

- GCS sidebar: new "Mode: <PX4 mode>" button -> Flight mode panel: tick aircraft, pick Offboard,
  Position hold, Altitude hold, RTL or Land; the current PX4 mode is highlighted and each request
  shows sending / sent to PX4 / accepted / refused (aerixis_gcs/frontend/shared/ui/js/flightctl.js, gcs.css;
  main.js?v=15, gcs.css?v=13). RTL / Land use the existing emergency path (FC guardian).
- GCS server: /api/mode with drone_ids -> DO_SET_MODE per MAVLink system ID, re-sent each second
  until the aircraft answers; COMMAND_ACK tracked in state.mode_cmds and logged.
- Onboard gateway: OFFBOARD -> AERIXIS core (it streams PX4's setpoints); POSCTL / ALTCTL ->
  VehicleCommand DO_SET_MODE straight to PX4, PX4's own ack forwarded (IN_PROGRESS then the result;
  3 s timeout = FAILED); heartbeat custom_mode = PX4's real nav_state (protocol.px4_custom_mode).
  Tests: test_protocol FlightModeTests.
- Verified: PX4 1.16 SITL (OFFBOARD -> POSCTL -> ALTCTL -> POSCTL -> OFFBOARD, acks 5 then 0) and on
  the real FC on the bench, disarmed, through GCS -> radio -> Pi -> PX4: POSCTL, ALTCTL, OFFBOARD all
  accepted in ~15 ms, heartbeat showed each. RTL / Land on the ground are refused by design (guardian:
  not airborne). Manual modes need RC sticks/joystick in flight; PX4 refuses POSCTL without position.
- Pi: image rebuilt with the gateway fix (build ok, ~1 h 15 min, no resets) and the onboard
  service recreated, so the fix is permanent now. Rechecked on the bench through the radio: POSCTL,
  ALTCTL, OFFBOARD accepted, GCS showed each; CPU idle 59 %. Camera still unreachable (A8 not
  answering at 192.168.144.25; tracker stops at "Startup center not verified").

## 2026-10-25: Pi CPU fix (rate gate), Pi-only image, bugs found and fixed

**Why AS2 used ~3.9 of 4 cores on the Pi.** Measured (top, py-spy): every Python rescue node used
20-50 % of a core, ~90 % of it inside ROS 2 Humble's Python executor, which rebuilds its wait set
for every message (a few ms on a Pi 5). With the real PX4 1.16 FC on Ethernet, AS2 publishes pose,
twist, IMU and /tf at ~100 Hz, and each Python node woke 100-370 times per second for data it uses
at <= 20 Hz. On PX4 1.14 the Pi's FC link was the old USB path and never connected, so no data
flowed: that is why it looked light. Plus ~65 log lines/s from AS2 behaviours ("Could not get
transform: earth" on every twist while there is no GPS origin), each handled by the gateway and
`ros2 launch` in Python. No simulator was running on the Pi.

Fixes:
- New C++ package aerixis/rescue_actions/as2_rescue_rate_gate (`rate_gate`): takes pose/twist/IMU (25 Hz)
  and /tf (30 Hz *per frame*, so a slow gimbal transform is never dropped) once, without decoding,
  and republishes them under `<drone>/rescue/in/...`. rescue.launch.py remaps the Python nodes
  (runtime, geolocator, payload, swarm agent, delivery zone, gimbal, surface, route) onto it; code
  unchanged; `rate_gate:=false` restores direct topics. AS2's C++ nodes keep the full rate.
- FC guardian: new launch/guardian.launch.py = guardian + its own gate for PX4 local position
  (20 Hz, height only). Own gate so it never depends on the AERIXIS core; either process exiting
  restarts the link. PX4 status / land detector / acks / emergency commands stay direct.
- MAVLink gateway: PX4 link liveness from vehicle_status_v1 (2 Hz) instead of 100 Hz odometry
  (param `px4_status_topic`); pose/twist through the gate.
- AS2 C++: the transform warning throttled to once per 5 s in takeoff/land/go_to/follow_path/
  follow_reference behaviours, the motion controller and as2_core tf_utils.
- Test: test_rate_gate.py (25 Hz pose, 30 Hz odom frame, every 10 Hz gimbal frame kept).

**Bugs found and fixed (deep check):**
1. *Battery reserve could never fire* (safety). AS2's PX4 platform publishes BatteryState.percentage
   as 0..100; the runtime compared it with the 0.25 reserve as a fraction, so a real battery at 18 %
   (18.0) never aborted. Live since PX4 1.16 bridges battery_status (1.14 did not: the PX4 failsafe
   flags were used, so SITL never showed it). runtime_node.battery_fraction(): 0..100 scale
   (param battery_percentage_scale), "no reading" (-1, NaN, not present) = unknown -> PX4 failsafe
   flags. Test: test_battery_fraction.py.
2. *Last stop-and-hover never sent; tracebacks on every link restart.* Humble's SIGINT handler shut
   ROS down before the nodes' finally blocks: the runtime's stop/hover publish failed ("publisher's
   context is invalid"), other nodes raised "rcl_shutdown already called". New
   as2_rescue_runtime/node_main.py: signals only stop the spin; the shutdown step runs with ROS up;
   all rescue nodes use it; gateway fixed inline. Test: test_node_main.py (SIGINT and SIGTERM).
3. *MAVLink waypoint missions failed on the Pi*: the gateway built them as polynomial-trajectory
   missions, a behaviour the Pi never starts. Pi gateway now `use_trajectory:=false` (go_to legs).
4. (earlier today) FC guardian and payload adapter used /drone0/fmu/... with a real FC (/fmu/...).
5. Found by the SITL check of the rate gate itself (PX4 1.16 Gazebo):
   a) *Landing aborted by touchdown.* The runtime's vibration check ran on the ground too: the
      touchdown bump (vibration 12.5, tilt 0.08 deg, altitude -0.04 m) latched AIRCRAFT_UNSTABLE,
      cancelled ManagedLand and hovered. The vibration window ("1 s" in code, 0.5 s in practice
      through a 50-sample buffer at 100 Hz) had become a full 1 s with gated IMU, so the bump
      outlasted the 0.5 s persistence; at 100 Hz it was luck. Now vibration does not count while
      AS2 is LANDING / LANDED / DISARMED (tilt and rates still do; an unstable aircraft should land
      anyway). Test: test_core.test_touchdown_vibration_does_not_abort_the_landing.
   b) *Takeoff cancelled, "vibration_rms unknown".* A strict 0.5 s window left the busy Python
      runtime (which drops IMU messages from its small queue) under the 10 samples needed. Now the
      original rule scaled to the gate: last 25 samples no older than 1 s (VIBRATION_SAMPLES), IMU
      through the gate at 50 Hz. The "data incomplete" warning now names the missing value.
   c) SITL script: an orphaned rate gate from the previous run doubled the gated topics (launches
      started in the background ignore SIGINT); the stop lists now include the gate and launches.
      On the Pi links stop as a process group, so this cannot happen there.

**Pi image is aircraft-only:** no trajectory generation (not used onboard; long compile), no
simulated camera (panel hides "Simulated" when it is not installed), no SITL/radio-hub scripts, no Tk
launcher window (web panel replaces it; entrypoint `gui` explains), no python3-tk, no tests or
avoidance evaluation results. The Pi's source copy (build input only) now holds just what the
Dockerfile copies: 93 MB -> 48 MB (Gazebo/simulator platforms, trajectory generator, laptop scripts,
docs removed; onboard.env kept). Nothing on the Pi's boot path used the removed files.

**Verified on the Pi 5 (new image, real PX4 1.16 FC over Ethernet, disarmed, no flying):**
CPU idle 0.5 % -> 58 % (onboard stack ~3.9 -> ~1.7 of 4 cores). Per process before -> after:
rescue_runtime 52 -> 41 %, mavlink_gateway 40 -> 21 %, swarm_agent 28 -> 10 %, fc_guardian 25 -> 7 %,
geolocator/surface/delivery/route ~20 -> 5-7 % each; rate_gate 5.5 %. PX4 odometry and AS2 pose
still 100 Hz; Python nodes get pose 25 Hz, IMU 47 Hz. "Could not get transform" ~3900/min -> 48/min.
Vehicle connected, battery 100 % from the PX4 failsafe flags (no battery reading on the bench: the
false 0 % / BATTERY_RESERVE abort is gone). Panel PIN works; "Simulated" camera option hidden.
Restart of the as2 + guardian links: 13 processes "finished cleanly", no tracebacks (AS2's own C++
nodes still report exit code -2 = stopped by SIGINT, upstream behaviour). Build: no-cache not needed,
~2 h with the AS2 layer; Pi did not reset (27 W supply). Camera still unreachable (A8 not on the switch).

Laptop checks: rescue 308 + gateway 22 + tracker 57 tests pass (gateway tests need
PYTHONNOUSERSITE=1 on this laptop: numpy 2 in ~/.local; the mesh test needs pyserial, only in
~/.local here, system-wide on the Pi).

## 2026-10-25: GCS "Onboard calibration" finds the Pi by itself

The page no longer needs the Pi's IP typed in (it changes with every hotspot). New
aerixis_gcs/onboard_discovery.py + GET /api/onboard/discover on the GCS server: scans the /24 of each
of the laptop's real interfaces on port 8090 (second pass with a longer timeout on a cold network)
and keeps hosts whose /api/state has the panel's own fields (drone_id, web_port). onboardcal.js:
saved address first; if empty or not answering, search, pick the panel with the selected drone's
ID (else the first), connect and remember it. "Search again" button forces a fresh scan; typing an
IP still works. Checked in the GCS: wrong saved IP -> searching -> connected to 10.181.33.84 in
4.4 s, Pi panel Calibration & checks shown. Backups: server.py.before_onboard_discovery_20261025,
onboardcal.js.before_autofind_20261025. main.js?v=14.

## 2026-10-25: Pi image clean-rebuilt for PX4 1.16; FC link switched to Ethernet/UDP 8888

Clean rebuild on the Pi 5 (build cache and old images deleted; the as2-data volume and onboard.env
kept): `docker compose build --no-cache --pull`, exit 0 in about 70 min, no power resets on the
27 W supply (throttled 0x50000 = earlier undervoltage, none during the build). The new image
as2-rescue-onboard:pi5 (3.66 GB) contains the PX4 1.16 code (fc_guardian on vehicle_status_v1,
GPS deg fields), the radio fix and the empty fmu_prefix fix, so no hot patches are needed any more.

Onboard service recreated on the new image. Panel PIN (user's) works. FC link changed in the panel
from the old USB serial (ArduPilot device path) to `fc_mode udp`, `fc_udp_port 8888`: the
MicroXRCEAgent now listens on udp4 8888. Radio: CP2102 present, gateway running on serial 57600.

**Verified later the same day (cable reconnected): PX4 1.16 data reaches AS2 over Ethernet.**
eth0 up at 100 Mb/s with 192.168.144.20 + 192.168.10.20 (also after an accidental Pi reboot); FC
192.168.10.14 answers ping (0.2 ms); `/fmu/out/vehicle_odometry` at 101 Hz; vehicle_status_v1,
GPS, battery, failsafe_flags, sensor_combined bridged; AS2 `platform/info` connected=true; panel
shows the vehicle connected, disarmed. No flying.

Bug found and fixed on the real FC: with an empty fmu_prefix (real FC publishes `/fmu/...`) the
FC guardian used the relative `fmu/...` = `/drone0/fmu/...` and never saw PX4 status (so it could
not command RTL/land); the payload AUX adapter had the same relative topics and no prefix setting.
fc_guardian.py: empty prefix = `/fmu`; payload_node.py: new `fmu_prefix` parameter; rescue.launch.py
and onboard.launch.py pass it on. SITL never showed it because it runs with `/drone0`. After the fix
the guardian reports ON_GROUND/disarmed from the real FC. Runtime tests 178 pass (run with an own
ROS_DOMAIN_ID: on the same Wi-Fi as the Pi the guardian test picks up the real FC's /fmu topics).
Hot-patched into the Pi container (survives reboot, lost on `--force-recreate`); source copied to
the Pi, so the next image build includes it.

Bench state seen (indoors): no GPS fix, so local/global/home position invalid and preflight fails;
battery reads 0 (no battery sensing on the bench); PX4 mode was RTL while disarmed. A8 camera at
192.168.144.25 does not answer ping (tracker restarting): check the camera's cable/power on the switch.

## 2026-10-24 (night, later): PX4 1.16 + Gazebo Harmonic SITL — geotag mission SUCCESS

Gazebo Harmonic 8.15 installed next to Garden 7.9 (nothing removed). PX4 1.16.1 SITL rebuilt
against it (gz-transport13/sim8). Fixes needed in the simulator runner (`~/px4_sitl/run_px4_sitl.sh`,
backup `.before_harmonic_20261024`): a v1.14 tree gets a `gz-garden/gz` shim (forces Garden), a
newer tree drops AeroStack2's Garden-built Gazebo assets from the paths and sources PX4's
`build/.../rootfs/gz_env.sh` (without it Harmonic loaded no sensor systems: "Accel Sensor 0
missing"); `sitl_mission_test.sh` sets GZ_IP=127.0.0.1. PX4 1.16 lost the `px4-rc.params` hook:
our SITL parameter block is now `ROMFS/.../init.d-posix/px4-rc.as2` (sourced after the airframe,
COM_OBL_ACT→COM_OBL_RC_ACT) plus NAV_DLL_ACT 0 — gz_x500 sets it to 2 and 1.16 then refuses to arm
without a GCS heartbeat on the FC. The user's real FC has NAV_DLL_ACT 0 (checked over USB), so the
field set-up (GCS via the Pi gateway) is not blocked.
Result: human_geotag_resume **SUCCESS** on PX4 1.16 + Gazebo — two people geotagged (47.39776,
8.54573 / 47.39783, 8.54554, ±0.97 m), coverage completed, RTL, landing. The 3 m corridor
failure seen with SIH did not occur: it was the SIH model's drift. Seen but recovered by the tree:
two "ResumeCoverage: Route refused (crosses outside/excluded area)" retries after the first geotag
— to be looked at; the mission still succeeded. Pi image still to be rebuilt (Pi offline).

## 2026-10-24 (late night): onboard AS2 moved to PX4 v1.16 messages; tested in PX4 1.16.1 SITL

Why: the user's FC is an Aeromind FMU v6X (Pixhawk 6X class, Ethernet) on PX4 **v1.16.1**; AS2 was
built for v1.14 messages. FC programmed over USB from the laptop: static IP 192.168.10.14
(net.cfg), UXRCE_DDS_CFG=1000 (Ethernet), UXRCE_DDS_AG_IP=192.168.10.20 (the Pi), port 8888,
MAV_SYS_ID 1 — verified after reboot (`netman show`, `uxrce_dds_client status`). It was in DHCP
"fallback" with DDS off before.
Changes: `aerixis/flight_controller/px4_msgs` → release/1.16 (pinned in as2_cli/projects.repos; v1.14 copy backed
up in the scratchpad). as2_platform_pixhawk: GPS from latitude_deg/longitude_deg/
altitude_ellipsoid_m (the old ÷1e7/÷1e3 scaling removed), BatteryStatus.design_capacity gone (NaN),
attitude setpoint roll/pitch/yaw_body gone. Only VehicleStatus is versioned in 1.16 →
`vehicle_status_v1` in fc_guardian, fc_health (and its test); failsafe `geofence_breached`,
`navigator_failure`; nav states POSITION_SLOW / EXTERNAL1. Pi gateway now listens to
`<fmu_prefix>/fmu/out/vehicle_odometry` (a real FC has no /drone0 namespace; before, the GCS would
never get position from the real drone). Panel FC mode label "Ethernet / UDP".
SITL: PX4 1.16 needs Gazebo Harmonic (laptop has Garden 7.9, kept for the 1.14 simulator), so the
test used PX4's built-in SIH simulator (`PX4_SIMULATOR=sihsim PX4_SYS_AUTOSTART=10040`,
`PX4_AUTOPILOT_DIR=~/px4_sitl/PX4-Autopilot-1.16`). sitl_mission_test.sh now runs in its own DDS
domain (77): with the Pi on the same hotspot, the simulated PX4 and the real onboard nodes saw each
other's topics.
Result (human_geotag_resume): take-off, survey, two geotags at the right coordinates (47.39783,
8.54555 / 47.39776, 8.54573, ±0.97 m — GPS reaches AS2 in degrees), RTL at 16 m, landing; FC
guardian reads vehicle_status_v1 (ON_GROUND/disarmed), fc_health decodes status, GPS (3D, 10
sats), no faults. **Found and fixed:** ResumeCoverage re-saved its own resume point at leg start, so
its goal moved ("Approved leg goal changed") — engine.py + test_resume_coverage.py (runtime 186
pass). **Still failing:** the run ends FAILURE because a survey leg left the 3 m route corridor
(about 4 m south drift); SIH also drifted ~2 m on take-off and ~6 m on landing, so SIH dynamics are
the likely cause, not the messages — not proven without Gazebo Harmonic. Pi image not rebuilt yet
(Pi off the network). No real flight until this is understood.

## 2026-10-24 (late): Pi image rebuilt with the radio fix; PX4 platform crash found and fixed

Image rebuilt on the Pi (detached build, BUILD_EXIT=0; full rebuild because the gateway sits in the
AS2 source copied early). After the restart: radio link OK (GCS "MAVLink active via Serial",
heartbeat 1 Hz, drone0 CONNECTED, PIN (user's) accepted, both radio ends 57600).
New defect seen on the real Pi: `as2_platform_pixhawk` died at start with InvalidTopicNameError —
an empty `fmu_prefix` became the text `''` (as2_core's config-file launch helper reads YAML as
text), so topics were `''/fmu/out/...`. SITL never hit it (it uses `/droneN`). Fixed in
`as2_rescue_runtime/launch/onboard.launch.py`: the key is left out of the generated config when
empty and `fmu_prefix` is passed to the platform launch explicitly; the platform now logs an empty
prefix and stays up. Hot-patched in the running container; the next image build keeps it.
The camera link is off in the Pi's saved settings (camera_mode off).

## 2026-10-24 (night): GCS telemetry radio works on the real Pi 5

Root causes, measured on the hardware: (1) both SiK radios' serial speed is **57600** (a test
pattern sent laptop → Pi arrived 120/120 at 57600, garbled at 115200); both ends now 57600.
(2) **Gateway bug:** with a serial radio `self.peer` stayed None (pymavlink serial links have no
sender address), so the gateway never sent a heartbeat or telemetry over the radio — fixed in
`as2_mavlink_gateway/gateway_node.py` (peer = the radio). (3) Pi power: the UBEC gave 4.59 V
(constant under-voltage, CP2102 errors -110); after the user's fix 4.84-5.0 V, no throttling.
Result: GCS "MAVLink active via Serial", heartbeat 1 Hz, drone0 CONNECTED / fresh. The fix is
hot-patched in the running Pi container; the image must be rebuilt to keep it after a recreate.

## 2026-10-24 (night): GCS menu "Onboard calibration"

`aerixis_gcs/frontend/shared/ui/js/onboardcal.js` (+ CSS in gcs.css, entry added in main.js after Logs & data;
backups `*.before_onboardcal_20261024`). Opens the drone's onboard panel full window, straight on
its Calibrate page (`http://<onboard-ip>:8090/#calib`): aircraft selector, address field remembered
per aircraft, Connect / reload / new-tab buttons, reachability check with a "connect to the
onboard computer" screen when it does not answer. Back button top left (also Esc, or going to
another GCS page) returns to the GCS unchanged; slide/blur animation (off with reduced motion);
phone layout. Above the app but under toasts and the emergency view. No file link with AS2: it
is the drone's web page over the drone's network (not the telemetry radio). Laptop test: opens,
loads the panel test copy, back/Esc, no browser-history entries added, unreachable address
handled, phone width without sideways scroll.

## 2026-10-24 (night): onboard panel redesigned — sidebar pages, widgets, calibration page, PIN

`aerixis/onboard_tools/onboard_web.py` page rebuilt (all earlier features kept): icon sidebar (bottom bar
on a phone) with six pages — **Home** (vehicle tiles: battery, GNSS, altitude, mode, camera,
mission; onboard links with restart), **Connect** (GCS radio, flight controller, mesh as segmented
buttons; baud lists; UDP-only fields appear only in UDP mode; plugged-in ports), **Calibrate**
(pre-flight checklist ✅/❌, FC sensor health + PX4 messages, gimbal check buttons centre / 45° /
straight down with live video), **Camera & AI** (camera mode + live video side by side, the AI
model card with its help folded away), **Drone** (identity + pairing token, safety switches as
toggles, change PIN), **Log**. Red dots on the sidebar flag a problem page.
New API: `POST /api/pin` (change PIN, 4-32 chars), `POST /api/gimbal` (pose centre/down45/down;
ground only, Track mode only; drops any lock for 10 s, then an absolute angle via the tracker's
control port). `AS2_PANEL_PIN` in onboard.env sets the PIN when the panel first starts.
Sensor calibration itself (compass, accel) is not in the panel: it runs on the FC via QGroundControl.
User's PIN: (set by the user, not recorded) (laptop test panel set; the Pi is set when it is next on the network).
Tested on the laptop: every page, wrong/right PIN, gimbal refused in Preview, PIN rule, toggle and
segmented saves, phone width without horizontal scroll.

## 2026-10-24 (evening): lock until the target leaves the frame, speed-based camera defaults

User's conditions: tracking 19-25 fps, fast detection, the lock must stay on the target until it
is no longer in the gimbal video, at the drone's flying speed.
**Defaults (panel card 7):** drone speed while tracking 5 m/s, min tracking 19 fps (A8 video is
25 fps), detection needed = speed ÷ 0.5 m (the drone moves at most ~one person width between two
AI checks), never below 5 Hz: 2 m/s → 5 Hz, 5 m/s → 10 Hz, 8 m/s → 16 Hz. Models too slow for
that on the board are locked. Pi 5 estimate: the 640x384 person model ≈ 10 Hz (just enough at
5 m/s), 512x288 ≈ 17 Hz, 320x192 ≈ 41 Hz — the benchmark on the Pi decides.
**Lock logic (`dual_tracking.py`), each change found with a ground-truth crowd-pan test:**
- a detector miss while other people are seen is a miss, not a conflict (was every "ambiguous"
  stop); a detection overlapping the target that belongs to someone else still stops the gimbal
  (ratio test: second overlap ≥ half the best);
- detector quiet (small target): a confident NanoTrack (score ≥ 0.6, away from the edge) keeps
  driving up to 4 s, unless the detector sees others but not ours (then the 2 s grace);
- NanoTrack may not jump more than ¾ of the box size per frame (was 1.25×/50 px: it hopped to
  neighbours);
- at the frame edge only fresh detections (≤ 0.3 s) move the gimbal; a target last confirmed at
  the edge is never re-attached to a "new ID" (that was always the neighbour);
- the selection is released when the target left the frame (1 s), was not seen for 5 s, or its
  identity stayed in doubt for 1.5 s; then the target nearest the centre is selected. Before, a
  selection could stay held forever with the gimbal stopped.
**Measured (laptop, same pan videos, detector every 2/3/5 frames, 53/120 px/s, gimbal not moving =
worst case):** original dualtrack2 logic: one lock never released, 10-60 frames driving on the
wrong person per run, on target 23-100 %; now: 0-7 wrong frames (only while a person half-exits),
on target 86-100 %, release + next target in ≤ 3 frames. Live pipeline on the paced video: gimbal
driving 91 % of frames (was 66 %), 25 fps. At 200 px/s with 5 Hz detection (faster than the speed
rule allows) OC-SORT loses IDs: 28 % on target — the reason detection must grow with speed.
Tests: tracker 57. Not verified: real A8 video and gimbal on the Pi 5 (tonight).

## 2026-10-24 (later): any-class detection, model library in the onboard panel, geotag fusion

**Detection of any class.** `tracker/src/detector_models.py` replaces the person-only NCNN
detector: any YOLO detect model (4 + classes rows, YOLO26/YOLO11/YOLOv8, end2end off), class
names and input size from metadata.yaml (or the ONNX metadata), class-aware NMS, person-only
shape rules (aspect, minimum height), other classes ≥ 8 px. Backends: NCNN, ONNX (onnxruntime,
now in the Pi image), RKNN (written, not run: needs an RK3588). HEF (Hailo) and TensorRT models are
recognised but their inference is not written yet: the panel keeps them locked. ONNX and NCNN of
the same model gave identical boxes on the laptop test image.
**Tracking of any class.** `dual_tracking.DualTracker`: one OC-SORT per class (track id =
class × 10000 + id, class 0 unchanged), the selection keeps its class (a dog box never continues a
person's track, nor confirms it), `--lock-classes` limits what the gimbal may lock on, other
detected classes are shown. Telemetry carries `label`, `box`, `model`, `selected_class`; distance
only for classes with a known height. **Safety:** the bridge reports a lock on a class not in its
`rescue_classes` parameter (default `person`) as *no lock* (`lock_state LOCKED_OTHER`): rescue
missions never geotag, drop or claim on a dog/car lock; the gimbal still follows it.
**Model library (onboard panel card 7 · Camera & AI models).** `tracker/src/model_library.py`:
- Board: the operator picks Raspberry Pi 5 / Pi 5 + AI HAT+ 13 or 26 TOPS / Vicharak Axon /
  Jetson Nano / Jetson Orin Nano / other; the panel reads the real hardware (device tree, CPU
  type, cores/threads, clock, RAM, /dev/hailo0 + hailortcli, RK NPU, Tegra, temperature) and warns
  when they disagree.
- CPU budget: measured from /proc for 0.5 s — AS2/flight processes, camera tracker, other; the
  detector gets the cores left after AS2, the camera pipeline (0.6 core) and a 0.25 reserve,
  capped by the detector cores setting. Chosen threads go to the tracker (`--threads`).
- Speed and lock: detection rate per model measured by the Benchmark button on the board (tracker
  Python, synthetic frames, detector cores), else estimated from published figures scaled by input
  pixels, model size and threads. Locked when the board has no runtime/accelerator for the format,
  or detection < minimum Hz (default 5) or tracking < minimum fps (default 16) — both editable.
  Locked models cannot be made active. Filters by type and resolution.
- Upload (PIN, after landing): zip of an export folder or a single .onnx/.rknn/.engine/.hef, up to
  300 MB; zip paths/links checked, class names / input size can be given when metadata is missing;
  .pt refused with the export command. Delete (not shipped models, not the active one). Activate
  with detect / lock classes → camera link restarts. All refused while armed or a mission runs.
- Shipped models (`tracker/models`): person 512-trained at 320x192 and 512x288, 640-trained at
  640x384 and 960x544, 80-class objects (yolo26n COCO) at 640x384; `model/` stays the default
  (person 512-trained at 640x384). Laptop CPU (2 threads): 85 / 55 / 32 / 14 / 31 Hz. A 960x544
  model gets 960x540 video (no upscaling): a person at 20 m is ~24 px there instead of ~16 px.
  Pi 5 estimates (2 threads): 41 / 17 / 10 / 4.7 (locked at 5 Hz) / 10 Hz — to be measured tonight.
**Geotag fusion.** `GeotagOverhead` now averages ≥ 5 overhead samples over 1 s (robust mean:
samples > 3× the median residual, min 1 m, from the median are dropped), each with its own GNSS
fix; the tag records samples, rejected samples, spread and a sigma (GNSS, angle error / √n,
spread). Timeout 3 s with at least one sample (never worse than before); a different person
under the camera adds no samples. Research basis: repeated measurements of a tracked target
reduce geolocation error (EKF / sliding-window least squares in the literature); GNSS bias is not
reduced by averaging and stays in the sigma.
**Tested:** tracker 48 (any-class decode, class-aware NMS, per-class lock, library rules, upload
safety, wrapper), package 9 (bridge class filter), runtime 176 (geotag fusion + outlier), manager
18, planner 70, avoidance 19, perception 3. Panel API exercised end to end on the laptop
(board, upload ONNX zip, benchmark 24 Hz, refusals). Tracker on a paced test video with the
80-class model: persons + backpack detected, lock on the chosen class (backpack) at 25-28 fps.
Not verified: anything on the Pi 5 (rebuild tonight), Hailo/RKNN/TensorRT inference.

## 2026-10-24: A8 tracker replaced by dualtrack2 + AERIXIS layer, nano model at 640x384

User's choice: the tracker code is now `A8_DUAL_TRACKER-dualtrack2` (its own gimbal control and
single-target DualTracker; the multilock1 multi-person policy, "fast" control profile and
single-person recovery are gone). Ported onto it: the AERIXIS layer (`as2_link.py` mission link +
gimbal attitude, telemetry fields for the bridge, SUPPRESSED state, rate pause during commanded
moves, options --min-person-height/--detector-cores/--as2-link/--control-port/--telemetry-port/
--attitude-in-preview) and the 2026-10-23 fixes (gimbal replies matched by time, detector on its own
cores, preview drawn only for viewers, ncnn pinned). dualtrack2 hard-coded a 50 px minimum person
height; it is now the option (24 px via the onboard wrapper). Backup of the previous tracker:
scratchpad `tracker_before_dualtrack2_20261024`.

Model: the user's `yolo26n_512_person` re-exported to NCNN at **640x384** (16:9; a 640x360 frame
fills it, 12 px bars instead of 44 % square padding; people ~25 % larger than at 512 for the same
cost). Validation (2 163 aerial images, .pt): 512 square P 0.695 R 0.443 mAP50 0.491 → 640 rect
P 0.708 R 0.474 mAP50 0.526 (the previous 9.45 M model: R 0.517 mAP50 0.578 at 512). NCNN export
checked against the .pt (top scores equal to 3 decimals). The tracker refuses a model exported for
another input size (metadata.yaml). Laptop run on a people-walking video: 527 detections, 0 stale,
OC-SORT → NanoTrack lock held (0.89–0.95). Tests: tracker 27 (8 new), package 7.
Person size vs altitude (A8 mini 720p, 45° down): ~26 px at 12 m, ~16 px at 20 m in the 640x360
frame — 20 m needs a lower size limit (16 px) or zoom; not changed (user's choice).
Open: Pi image rebuild + camera test (the Pi is not on the laptop's network today).

## 2026-10-23: real Pi 5 bring-up — camera, gimbal, person detection speed

Pi 5 (Ubuntu 24.04, 10.140.40.84) runs the arm64 onboard image built on the Pi; laptop GCS on the
telemetry radio, drone0 paired. Findings and fixes:
- **FC runs ArduPilot** (USB "ArduPilot Pixhawk1"): AERIXIS needs PX4 (uXRCE-DDS). Open: flash PX4
  v1.14 (operator's decision; erases ArduPilot calibration).
- **A8 mini unreachable**: eth0 had no address → 192.168.144.20/24 (netplan 60-aerixis-camera.yaml).
- **Gimbal never verified / no gimbal attitude**: this A8 firmware replies with its own sequence
  counter, the tracker matched replies by ours → startup centring always failed ("tracking was not
  started") and AERIXIS never got gimbal angles (GeolocationValid false). Now one query in flight,
  matched by command and time, late replies never taken as fresh (`siyi_startup.py`, `as2_link.py`,
  7 new tests incl. stale/no-ACK/NACK/moving still failing).
- **Tracker death hidden**: launch kept running → link showed "running"; now the launch ends with the
  tracker so the service restarts it (5–60 s backoff).
- **Detection 450–600 ms (all results discarded as stale > 0.4 s)**: the model is the 9.45 M "small"
  network (mislabelled nano). Kept: on 2 163 validation images it finds more people than the real
  nano model (recall 0.52 vs 0.45, mAP50 0.58 vs 0.50). Pi benchmark: 240 ms on 2 free cores, 450 ms
  when sharing cores 2–3 with video decoding and the tracker loop; more threads are slower. Now the
  detector process has cores 2–3 to itself (`--detector-cores`), the tracker loop 0–1, flight nodes
  unpinned. ncnn pinned to 1.0.20260526 (1.0.20261020 was 25 % slower). Measured on the Pi in track
  mode: 450–600 ms -> 310–350 ms per inference, ~80 % of results used (before: 0 %).
- **CPU**: `rescue/state` 20 Hz -> 10 Hz plus immediate on any safety-relevant change (flags,
  operation, hold, abort/mode, payload transaction): every reader accepts 0.5 s (guardian 3 s). The
  preview HUD is drawn and JPEG-encoded only while someone watches :8080. The camera link backs off
  5→60 s when the tracker keeps failing its start-up check (it reset to 5 s before). Remaining cost is
  rclpy per-message overhead for the camera topics (3 per frame at ~26 fps) — merging them is a
  larger follow-up. `a8_gimbal` (runtime gimbal_node, not launched) still matches by sequence number.
- **Steady state on the rebuilt image** (track mode, 2 min, 100 inferences): median 363 ms (p10 346,
  p90 378), result age median 399 ms → ~60 % of results used (0 % before), tracking starts. Still
  above the tracker's 0.4 s observation window (not changed: it bounds how old a person position may
  be when the gimbal acts). Pi CPU ~85 %: detector 1.3 cores, tracker loop 0.75 (was 0.96 before the
  preview change), AS2/AERIXIS nodes ~1.2 (runtime 37 %, MAVLink gateway 28 % with no FC, track
  logger 11 %, camera bridge 12 %). Next: cut that node cost (merge the 3 camera topics per frame,
  gateway idle loop, logger) so the detector gets its 240 ms.
- **Node CPU cut (same day, later)**: runtime + track logger take the camera data as one
  `vision/frame` per frame (target + gimbal + tracks; same data and rate, both bridges publish it, the
  separate topics stay for the other readers; runtime `camera_topics:=separate` for other sources);
  the track logger takes position/speed from rescue/state instead of pose/twist at odometry rate;
  MAVLink gateway polls at 50 Hz (still drains everything, 2 reply frames per poll = same 100/s).
  Not done on purpose: throttling vision/target (the runtime uses it for centring, overhead and
  OverheadDropReady) or the tracking topics. Measured on the Pi, track mode, 90 s: inference median
  **300 ms** (p90 319), result age mean 340 ms, 6/76 over 400 ms → ~92 % used. Note: with PX4
  connected, pose/twist/IMU arrive at odometry rate in several Python nodes — measure again then.
- **Camera** went offline once during testing (no ping, ARP incomplete), back ~10 min later; the
  first centre check after that failed and the retry passed (yaw sits near the ±3° limit: −2.9…−3.0°
  centred once, 0.3° / 2.0° other times) — worth a gimbal centre calibration in SIYI's tool.

## 2026-10-23: GCS emergency view only on a real emergency, automatic reset after a flight, Pi image

- **Emergency view** (`aerixis_gcs/frontend/shared/ui/js/emergency.js`) opens by itself only when AERIXIS core has
  failed on an aircraft in the air (not running on the Pi, or the FC guardian took over after losing it)
  and closes by itself when that is over ("Emergency over"). Aborts, PX4 faults, battery, link loss,
  mission failures and the operator's own RTL/LAND are toasts only (alerts.js). The Emergency button
  still opens it for every aircraft. SITL: drone0's runtime killed at 10 m -> view opened within ~3 s,
  guardian RTL landed it, view closed after 26 s.
- **Automatic reset after a flight** (`autoreconcile.js`): the manager clears its lockout itself only
  after a SUCCESS mission; a FAILURE/cancelled/aborted one that landed normally needed Reconcile every
  time. The GCS now reconciles by itself once no mission runs, PX4 reports disarmed, status is fresh and
  the FC reports no fault (the aircraft re-checks disarmed-on-ground); a pop-up names each aircraft and
  what is reset. FC faults are never cleared automatically. Setting: bell -> "Reset after each flight".
  SITL: both drones reset 6–10 s after landing from a FAILURE mission; the next mission started at once.
- **Pi mesh: base station + LoRa fallback** (user: the image lacked the swarm/AI design): the agreed
  design (base-station IP network main, LoRa long-range fallback) was not implemented — the bridge ran
  LoRa *or* UDP. `mesh_bridge transport:=both` (now the default `mesh_mode`): every frame over UDP at
  full rate and over LoRa at the modem rate, always on, duplicates dropped by the receivers, missing
  modem retried while UDP carries on; per-link health. Panel/GUI offer the mode; the panel's Mesh card
  shows both links, the separation and the AI avoidance state. Real-process tests with a pty "radio":
  LoRa-only delivery with UDP dead, no duplicates with both, UDP without a modem (3 tests). Swarm and AI
  still need a mesh passphrase on every drone (without it the drone flies alone).
- **Pi 5 image**: `docker/raspberrypi5/Dockerfile.onboard` rebuilt (amd64 test image on the laptop:
  brain v4 with 43 inputs, area walls, take-off/arm checks, driver fix). The Pi builds its own arm64
  image (`docker compose build`, ~40–60 min the first time). `as2_pi.sh failsafe` and the container's
  `/entrypoint.sh failsafe RTL /dev/ttyACM0` now pass the separation setting as the return-height step.

## 2026-10-23: avoidance stage 4 — 3 m separation (RTK), AI return at mission height, brain v4

Operator choices: 3 m separation (RTK on every drone, experts only; default stays 10 m) and, with AI on,
return home at mission height through the avoidance layer. One `minimum_separation_m` now drives the
gate, the avoidance radius, the brain and the return step; PX4 emergency RTL heights 16 / 19 / 22 m
with 3 m (16 / 26 / 36 m with 10 m). Brain v4 retrained for both rules (43 inputs, same neighbour rule
as onboard); 6 000 unseen encounters per rule: 0 collisions, 0 under 3 m, all completed, 1.7 % faster
than ORCA (10 m: all completed vs 2968/3000, under 10 m 2 vs 4). Gazebo SITL faults found and fixed:
take-off on a disarmed FC (PX4 refused to arm, AS2 reported ARM) now fails in 8 s / no climb in 20 s;
return/land on the ground end at once; landing waits for the velocity hand-back; AI commands limited to
1.5 m/s^2 and the AI return keeps the nose; driver sent a yaw pose with position (0,0,0) into a controller
still in POSITION mode (PX4 got 41 m/s for one cycle) — now real position + own SPEED ack; planning-area
edges are hard ORCA limits (operator's 26 x 28 m area: "detour left the planning area"); refused legs fail
in 5 s with the reason instead of hovering. SITL: head-on and the operator's small-area mission both
complete cleanly (heights <= 15.9 m). Tests: runtime 169, avoidance 19, manager 18, planner 69.
Details `docs/AVOIDANCE_STAGE4.md`.

## 2026-10-23: in-flight avoidance stage 3 — onboard, GCS "AI" switch, Gazebo SITL

Avoidance layer in the rescue runtime (brain + ORCA shield fly route legs by velocity when ON; OFF = usual
GoTo), velocity in mesh frames, 25 m avoidance corridor inside the area, signed manager switch (OFF at
every start), GCS menu "AI" button + card status, planner flies KML LineStrings named after drones.
Gazebo SITL head-on (2 drones, same line): AI off -> both missions stopped by the gate (9.5 m); AI on ->
both completed, closest 15.1 m during the legs. Found and fixed: route corridor (3 m) too tight for
avoidance; return height step 5 m -> 10 m (returning drones crossed 5.6 m apart vertically). 3-drone
run not completed (laptop overload, drone2 SITL GPS/estimator). Retry: fixed the SITL ground (60x40 m,
drone2 fell off it), vehicle-data age mismatch ('NoneType' on legs), avoidance of grounded drones, mesh
ports in the ephemeral range (now 24800+), origin only from a steady GNSS fix; 2-drone head-on with all
fixes: both completed, 15.1 m on the legs, 10.6 m on the way home. 3 drones still not flown: PX4's own
simulated sensors time out on this laptop. Details `docs/AVOIDANCE_STAGE3.md`.

## 2026-10-23: in-flight avoidance stage 2 — learned brain with ORCA shield

PPO-trained policy shared by all drones (39 inputs from its own mesh view, decides every 0.5 s, ORCA
shield every 0.1 s, 28 KB NumPy model, ~8 µs per decision). On 9 000 unseen simulated encounters vs ORCA:
0 collisions (both), under 10 m 1/4500 vs 6/4500, mission time +6 % vs +11 %, overtaking fixed, head-on
always on the right; crowds 897/900 completed vs 899/900. Three training runs (run 1 speeded, run 2
slowed down — both caught and fixed in the reward). Details `docs/AVOIDANCE_STAGE2.md`. Model shipped in
`as2_rescue_avoidance/models/brain.npz`; tests 15 pass. Simulation only — stage 3 (onboard + GCS AI
toggle + Gazebo SITL) not started.

## 2026-10-23: in-flight avoidance stage 1 — simulator + ORCA baseline

New package `aerixis/collision_avoidance/as2_rescue_avoidance` (simulator with base-station / LoRa link models, ORCA
shield with right-hand passing, 5 encounter families, evaluation CLI). 13 500 simulated episodes:
today's stop gate never collides but aborts ~98 % of missions that meet another drone and still dips
to 7.7 m; ORCA completes 99.9 % with 0 collisions, head-on always passes on the right; 5 brief dips to
9.2–9.9 m (GNSS error) and 3 unfinished encounters remain. Details: `docs/AVOIDANCE_STAGE1.md`. Tests 11
pass. Not flown in Gazebo or on drones yet; nothing in the onboard runtime uses it yet. Next: stage 2
(learned policy), stage 3 (onboard + GCS AI toggle).

## 2026-10-23 (later): cancel lands, menu flight controls, GCS without AS2 files, safety review

User report: cancelling a mission left the drone hovering; Orbit person: drone0 only yawed, drone1 failed.

- **Orbit person "only yaw"** is mission 2 working as designed (hold a station, sweep yaw until a person is
  seen). The run used `sample_field_mission.kml` (26x28 m); the simulated people (6,-28) and (-5,16) are
  outside it, so nobody could ever be detected. Use a larger KML, or `launch/sim.sh start N --persons ...`
  inside the area.
- **drone1 failed 0.65 s after arming**: the outer SafetyGate (VehicleHealthy) dropped while AS2's platform
  paused its topics for the PX4 arm request (laptop load average ~16). Fix: on the ground (last state
  DISARMED/LANDED) FC data may be up to 3 s old (`ground_vehicle_max_age_s`); airborne stays 1 s. The runtime
  now logs why readiness is lost (`Vehicle readiness lost: <stale data | incomplete | tilt/rate/vibration |
  abort reason>`), also as `flags.health`. Tests in test_core.py.
- **Cancel in flight now returns or lands**: the manager halts the tree and asks the FC guardian for the
  mission's emergency action (Plan setting, RTL by default); PX4 flies it; nothing is sent on the ground.
  SITL: cancel at 10 m → PX4 RTL confirmed at once → landed and disarmed in 21 s.
- **AS2 platform stayed FLYING after PX4 landed by itself** (guardian RTL/LAND, auto-disarm): AS2 only
  accepts DISARM from LANDED, so the next arm/takeoff and Reconcile were refused until a restart.
  `as2_platform_pixhawk` now walks LAND → LANDED → DISARM when PX4 disarms. SITL: FLYING → DISARMED at
  PX4's disarm, Reconcile then accepted.
- **Start refused while the runtime holds an abort** (manager `can_start` and `start`), e.g. an abort that
  survived a restart; before, the drone armed and the tree failed on the ground. Sim start-up reconcile
  retries 2 min and prints the result.
- **Lost `get_origin` reply** (DDS discovery settling) left drone0 without an earth frame for good (take-off
  "earth → base_link" TF errors, platform EMERGENCY). Route publisher now retries after 5 s.
- **Menu flight controls** (custom_gcs, every page, bottom of the menu): Safety switch (server-side, SAFE at
  every GCS start: Start refused from every window; RTL/LAND/DISARM never blocked), RTL, Land (FC guardian →
  PX4), Disarm (all aircraft ticked by default in a picker). DISARM: AERIXIS core force-disarms PX4 (it would
  stop the motors in flight), so the onboard **gateway refuses DISARM unless platform info is fresh and
  LANDED/DISARMED** (test GcsDisarmTest). Menu icon hides/shows the menu (icon rail on wide screens, drawer
  on phones/tablets; checked at 1024 and 375 px, no sideways scroll).
- **GCS has no file link to AS2 any more**: removed "Add simulated aircraft" (it read
  `~/.local/share/as2-sitl` tokens) — add every aircraft with ID, system ID and token (`launch/sim.sh
  pairing` / `launch/onboard.sh token`); the planner is a copy in `aerixis_gcs/vendor/as2_rescue_planner`
  (`tools/sync_planner.sh`, version stamp) instead of an import from `~/aerostack2`; the laptop BT runner
  (`/api/tree/run`, unused) needs `AERIXIS_LOCAL_BT=1`. Backups `*.before_no_file_link_20261023`,
  `*.before_sidebar_controls_20261023`.
- Tests: runtime 148, manager 17, gateway 22, planner 67 pass; as2_platform_pixhawk built.

**Safety review — still to do (not changed):**
1. ~~Person approach/orbit ignores peer separation~~ — **done 2026-10-23**: in a fleet mission ApproachOverhead
   and OrbitTarget hover in place (height kept, camera on the person, orbit laps not counted) while
   SeparationSafe or PeersFresh is false, and continue when it is safe again; a single hold longer than
   `SEPARATION_HOLD_S` (60 s) fails the response with `SEPARATION_HOLD_TIMEOUT` (the tree's lost-person
   branch releases the person and resumes). Shown as `rescue/state.hold`, runtime log "Person response
   holding …", GCS drone card "Now" row. Tests: approach hold/resume, orbit hold bounded without lap
   progress, single drone never holds (runtime 153 pass). SITL with the run-4 layout: both SUCCESS, min
   spacing 18.1 m — separation never went unsafe, so the hold path is verified by unit tests only.
2. ~~"RTL all" at one height~~ — **done 2026-10-23**: every drone returns at 30 m + 10 m x (system ID - 1) (step raised from 5 m after Gazebo SITL: two returning drones crossed 5.6 m apart vertically)
   (`as2_rescue_runtime/rtl.py`). PX4 RTL: `px4_failsafe_params.py` sets `RTL_RETURN_ALT` and
   `RTL_CONE_ANG` 0 (SITL: drone0 30 m, drone1 35 m confirmed). AERIXIS core ReturnToLaunch climbs in place
   to that height, then flies home level (`system_id` passed by the onboard launch; params
   `return_altitude_base_m` / `_step_m`). SITL RTL-all from the GCS: peaks 30.3 m and 34.2 m, both landed.
   Tests: runtime 150 pass. The base (30 m) must clear obstacles and the mission altitude.
3. PX4 geofence from the KML area (`GF_ACTION` RTL) so PX4 enforces the boundary even if AERIXIS core fails;
   today only AERIXIS core checks the area.
4. Telemetry (GCS) link loss: drones keep flying their mission by design; decide whether a long loss should
   return them (onboard timer in the gateway).
5. Low battery on real hardware: PX4 v1.14 does not bridge battery_status; check `COM_LOW_BAT_ACT` /
   `BAT_CRIT_THR` on each FC and do a bench test.
6. Real FC: RC kill switch and mode switch configured; compass/accel calibration; arming checks visible in
   Swarm start (already shown from PX4 data).
7. Two GCS windows can overwrite each other's upload (see below).
8. GCS emergency view opened once with "No aircraft registered" after a GCS restart (empty fleet poll) —
   should not open on an empty fleet.

## 2026-10-23: custom builder mission and watch re-station flown in 2-drone SITL; 2 runtime bugs fixed

Custom mission made in the GCS builder (camera, Watch stations, geotag + orbit 10 m x 1 lap + continue
searching, RTL/RTL), 100x80 m KML (stations drone0 (0,-20), drone1 (0,20)), planned/uploaded/started from
the GCS, `launch/sim.sh start 2 --persons ...`.

- **Fixed: a person seen during the watch itself was never handled** (every watch mission, built-in mission 2
  too). `ScanArea` was not in the runtime's `PREEMPTIBLE` list, so the response branch's `PauseCoverage` was
  refused ("Another rescue operation owns the runtime"); the geotag/orbit branch failed, the fallback
  released the person as lost and the watch restarted, every sweep (~30 s), forever. Earlier SITL runs only
  ever detected people during the station leg (`SurveyWaypoint`, pre-emptible). Fix: `engine.py`
  `PREEMPTIBLE` + `ScanArea`; test `test_detection_preempts_running_watch`.
- **Fixed: watch re-station aborted the mission** the first time it ran in ROS. `runtime_node.tick()` logged
  "Watch <state>" with warning or info from one call site; rclpy raises "Logger severity cannot be changed
  between calls", the tick exception latched an abort → `ScanArea failed: ABORT_LATCHED` → RTL. Fix: one call
  site per severity; ROS test `RuntimeWatchLogTests` (fails on the old code). `RescueRuntime(args=None)`
  now takes CLI args like `RoutePublisher` (for the test).
- **Fixed (GCS)**: builder orbit Radius/Laps boxes were 22x17 px (`.tgl input` hit the number inputs);
  now `.tgl input[type=checkbox]` (custom_gcs `ui/css/gcs.css`, backup `gcs.css.before_builder_input_fix_20261023`).
- Also: rescue_ws install was stale (planner install had no `features.py`); rebuilt.

SITL results (after the fixes):
- Run 2, person (-5,16): drone1 found the person on its station leg, geotag 0.7 m from truth (±1.9 m),
  orbit 1 lap, release, back to watching; drone0 watched 300 s; both RTL + landed. SUCCESS.
- Run 6, person (-10,0), drone1 started when drone0 claimed: drone0 (watching) pre-empted ScanArea, geotag
  0.6 m off, orbit; drone1's station leg **stopped short** ("drone0 orbit nearby"), **re-stationed** to its
  own alternate (35,25), watched there; drone0 flew back to its planned station after the orbit. Both
  300 s watches SUCCESS ("watch re-stationed 1 time"), RTL, landed. Min 3-D spacing 17.7 m, separation
  never unsafe, drone1 >= 28 m from the person during the orbit (zone ≈ 26 m). **Re-station path now
  verified in SITL.**

- **Fixed: Start could hang forever ("RUNNING", nothing flies, Cancel ignored).** `bt_service_node.hpp`
  (Arm/Disarm/Offboard) called `wait_for_service()` with no timeout in the node constructor, before the
  runner's first event; SIGINT/SIGTERM did not stop it. Seen when the laptop's Wi-Fi changed network
  (06:03 drop, new IP 06:06): the running SITL nodes kept talking to each other (GCS all green) but the
  runner started at 06:10 could not discover `set_arming_state`. Now bounded by the runner's existing
  `wait_for_service_timeout` (5 s) and throws → `finished ERROR "Service set_arming_state not available
  after 5000 ms"` (checked: exit after 5.2 s). Also fixed the action node's broken error string
  (`std::string("…%s…", c_str())`). as2_behavior_tree rebuilt, 6/6 gtests pass. Troubleshooting note in
  `launch/README.md` (restart the stack after a network change).

- **Changed: the ground lockout clears itself after a normal flight.** The manager sets `hold_lockout` at
  every Start and used to clear it only on the operator's Reconcile, even after a perfect landing. Now, when
  the run ended SUCCESS and the FC reports the aircraft disarmed and landed for >= 1 s (`platform/info` from
  PX4 over XRCE-DDS, the same evidence Reconcile uses), the manager runs the same reconcile by itself (log:
  "Ground-state reconciliation complete (automatic: …)"; retried every 5 s if refused). Failed, cancelled
  or interrupted runs keep the lockout for the operator's Reconcile. GCS Swarm start text now says which
  case it is and where the Reconcile button is (`preflight.js`, backup `.before_lockout_text_20261023`).
  Test `test_lockout_clears_itself_only_after_success_on_the_ground`; manager suite 15 passed. SITL: 2-drone
  orbit → both SUCCESS, both unlocked within seconds of landing.

Open, found today (not changed — design decisions):
- **Person response ignores peer separation.** Approach/Orbit/Geotag are not under the SeparationSafe gate
  (only search and watch legs are). Peers avoid a claimed orbit through keep-out zones, but an aircraft
  taking off or landing inside the zone cannot: run 4 (person 18 m from drone1's launch) drone0's orbit
  passed 9.1 m from drone1 climbing out / returning (drone1's own gate tripped → RTL). Options: hold the
  orbit while separation is unsafe, or keep the take-off of a peer blocked while its launch point is in an
  orbit zone.
- Two GCS windows can overwrite each other's upload without warning (the onboard tree is whatever came last;
  Start uses the onboard mission). Seen today when a second window uploaded another plan 19 s later.
- GCS log noise: watch missions report "PersonIncident failed (×N)" every tick (ForceFailure by design).

## 2026-10-22 (late): one launcher per system, onboard control panel (headless Pi)

- `launch/gcs.sh`, `launch/sim.sh`, `launch/onboard.sh` (see `launch/README.md`): start / stop / status / logs,
  each in the background with pid and log files in `~/.local/share/aerixis`. `onboard.sh start [--sim|--docker]`,
  `onboard.sh install` (systemd + desktop autostart of the panel).
- Onboard control panel `aerixis/onboard_tools/onboard_web.py`: the last supervised link (`web`, port 8090). It is a
  browser page served by the Pi, so it works on Ubuntu Server without a screen. It sets up the GCS radio, FC link,
  A8 camera (plus a link to the A8 tracker's own dashboard), mesh, identity/pairing and safety switches; shows link
  states, live PX4 data and the onboard log. Changes need a PIN (`token` action). Flight links are refused while
  armed or on a mission. Settings fixed by `AS2_*` env are read-only, so the Docker `onboard.env.example` now
  only sets the identity and leaves the rest to the panel.
- `open_panel.sh` (the last step of an onboard start) waits until every link is running, or until only links
  waiting on hardware remain for 30 s, then opens a browser window (desktop) or prints the addresses (headless).
- Fixed: `route_node` blocked the provisional GNSS origin on a fresh install (no `state.json`), which caused a
  transform-warning flood. The manager and route node used different mission folders when
  `AS2_MISSION_STATE_ROOT` was set. Launcher stop left the SITL onboard processes running: a background bash
  ignores SIGINT, so the launcher now sends TERM after INT.
- Verified on the laptop: `sim.sh start 1` → GCS shows drone0 CONNECTED; `sim.sh start 1 --px4-only` +
  `onboard.sh start --sim` → all 7 links running in 16 s, panel opened last, token + PIN printed; stop leaves no
  processes. Not verified: `onboard.sh install`/autostart on a real Pi desktop, the panel inside an arm64 image.

## 2026-10-22 (late): product rebranded to AERIXIS (user-visible text only), logo + GCS loading splash

Spelling: AERIXIS (the user corrected an earlier "AERXIS"). The raster logo has no I after R; the SVG logo set adds it (user's choice) and drops the raster's second small A (Λ) after the mark, so the logo reads A-ERIXIS with the mark as the A.

The product the operator sees is now **AERIXIS** (all caps, as in the user's logo). Scope chosen by the user:
"everything you see" — internal names are unchanged so builds, systemd and the Pi image keep working
(`as2_*` packages/dirs, Python modules, C++ namespaces, ROS topics/services/actions, message types, file names,
env vars `AS2_*`, storage keys `as2gcs.*`, the `X-AS2-GCS` header, STATUSTEXT protocol `LINK|AS2|…`, guardian state
`WAITING_FOR_AS2`, BSD licence/copyright notices). In this file and the other docs, "AERIXIS core" = the onboard
AeroStack2-based stack. Credit line kept in the GCS About dialog and READMEs: built on the open-source AeroStack2
framework (BSD licence).

- **Logo** (`aerixis_gcs/frontend/shared/ui/brand/`): user's original raster (`aerixis-logo-original.webp/.png`), SVGs traced from it
  (`aerixis-logo.svg` navy #0B2347 + teal #04A9B3, `aerixis-logo-dark.svg` light on dark, `aerixis-mark*.svg`,
  `aerixis-icon.svg` + 512/192 PNG, `web/favicon.ico`), generator `aerixis_gcs/tools/make_brand.py`.
- **GCS** (`/home/prince/aerixis_gcs`, not git; originals in this session's scratchpad `gcs_backup/custom_gcs_orig.tar`):
  title, favicon, sidebar brand tile (logo + "Mission control", click = About), footer, all UI text, toasts, emergency
  view, preflight/connect/logs pages, classic.html + web/js, BT catalogue descriptions, download names
  (`aerixis-*.json/.xml`), server messages/banner (server.py; **live after the next GCS restart** — not restarted),
  start_gcs.sh, README, GUI-README. Guardian state names are shown via `guardianText()` (links.js), so
  `WAITING_FOR_AS2` reads "waiting for core".
- **Loading splash** (`ui/css/splash.css`, `ui/js/splash.js`, top of `index.html`): frosted card, logo settles in
  (A rises, swoosh sweeps, letters follow), slim bar over the real steps (interface, `/api/state`, `/api/fleet`,
  mission catalogue, maps + imagery probe). Fades into the app; error card (Retry / Open anyway) on a failed step,
  missing script, 8 failed state polls or 25 s; Esc / "Open now" skips it; reloads in the same browser session skip
  the intro. Light + dark checked in the built-in browser. `start_gcs.sh` / `1_launch_gcs.sh` / `launch_gcs.sh` now
  open the GCS in a Chrome app window (else xdg-open) once the server answers (`open_gcs_window.sh`,
  `GCS_OPEN_BROWSER=0` disables).
- **Onboard, text only**: Pi launcher GUI (`as2_pi_launcher.py` title/labels/messages), `as2_pi.sh` usage,
  `as2_onboard_service.py` banner/log lines, `onboard_links.py` errors, systemd `Description=` lines, guardian detail
  texts (`guardian.py`: "AERIXIS core alive / lost …"), runtime/engine/route error texts that reach the GCS, gateway
  and A8-tracker log lines, laptop launch-script echo output, docs prose/headings (`mdbrand` pass skipping code).
  Python suite: 290 passed (rescue_ws/src), gateway tests 21 passed; all GCS JS `node --check` ok.
- **Intentional leftovers**: the repo-root README keeps the upstream AeroStack2 README (framework docs, licence)
  below a new AERIXIS intro; `Aerostack2` in licence headers and `setup.py` maintainer fields; `ros_inspector` shows real
  ROS node/package names (`as2_*`); script names such as `launch/2_launch_as2.sh` quoted in UI hints are real file names.

## 2026-10-22 (night): external mode change ends the operation; gateway obeys only its own system ID

Closes two follow-ups of the FC guardian work below. Python only (rescue runtime, MAVLink gateway);
no BT, C++ or PX4 change.

- **External mode change** (`as2_rescue_runtime` `engine.py` `Engine.mode_guard`, `runtime_node.py`):
  the runtime now reads PX4's own OFFBOARD flag from `platform/info` (AERIXIS's PX4 platform copies
  `vehicle_control_mode.flag_control_offboard_enabled`). Armed, AERIXIS platform state not
  DISARMED/LANDED, OFFBOARD seen earlier in this arming, and OFFBOARD now off = another mode flies
  the aircraft (RC pilot, FC guardian, GCS RTL/LAND, PX4 failsafe). Then, at once:
  - the running operation (GoTo leg, velocity op, return, land, hold…) ends **FAILURE** with
    `EXTERNAL_MODE_CHANGE: PX4 left OFFBOARD (now RTL); AERIXIS core stopped its operation and does not
    resume it` (PX4 mode name from `fc_guardian/state` when fresh); the GoTo is cancelled, velocity
    streaming stops (one zero twist), gimbal tracking off;
  - the mission is aborted (`ABORT_LATCHED` with this reason in `rescue/state.flags.reason`);
  - while PX4 stays out of OFFBOARD, **every** operation except `ReportObservation` fails at once,
    recovery ones included — AERIXIS never fights the external mode;
  - AERIXIS's hover reference is re-frozen at the measured position every 2 s, and again the moment
    PX4 is switched back to OFFBOARD, so a switch back holds where the aircraft is and never flies
    the old leg or back to where the takeover began. After that only return/land operations are
    accepted (the existing abort rule); a new leg or `ResumeCoverage` is refused. The latch is
    cleared only by the ground reconcile (disarmed, landed).
  - Not a takeover: OFFBOARD set/dropped on the ground (armed or not), PX4 disarming at touchdown,
    a flight that never was in OFFBOARD this arming, silent `platform/info` (last decision kept;
    the guardian covers a dead AERIXIS).
  - Shown: `rescue/state.mode_change` (latched reason), `rescue/state.external_mode`,
    `vehicle.offboard`; runtime log error on the change, warning on the switch back.
- **Gateway target filter** (`as2_mavlink_gateway` `protocol.command_route`/`addressed_to`,
  `gateway_node.handle_message`): on the shared radio every COMMAND_LONG and COMMAND_INT is ignored
  (no ACK, reply path untouched) unless `target_system` is this aircraft's `system_id`. Target 0
  (all aircraft) is honoured only for the fleet-wide emergency RTL/LAND (NAV_RETURN_TO_LAUNCH,
  NAV_LAND to component 0/1, DO_SET_MODE AUTO/RTL|LAND). Same rule (own ID only, never 0) for
  MISSION_COUNT / MISSION_ITEM(_INT) / MISSION_CLEAR_ALL and MANUAL_CONTROL (`target`), which
  would otherwise start, clear or stick-fly every drone in range. COMMAND_INT is accepted for the
  emergency path only; any other COMMAND_INT for this system gets ACK UNSUPPORTED. Before this,
  an ARM/TAKEOFF/mission sent to system 1 acted on every gateway on the radio.
- **Stale test fixed**: `test_protocol.py` now expects `trajectory_generation` (the default) and
  checks `go_to` with `use_trajectory=False`.

Verified (software only):
- `as2_rescue_runtime/test/test_mode_change.py` (11): takeover mid-leg → leg FAILURE with reason,
  stop + track off, no motion; back to OFFBOARD → hover re-frozen, no move, new leg and
  ResumeCoverage refused, ReturnToLaunch accepted; no motion of any kind while external (RTL, land,
  recovery, hold, orbit, track, waypoint) while ReportObservation still works; takeover between
  operations; re-anchor every 2 s; stale platform keeps the decision; no false takeover on the
  ground / at disarm / in a never-OFFBOARD flight; no platform evidence = unchanged behaviour;
  ground reconcile clears; two ROS wiring tests (`platform/info` + `fc_guardian/state` → engine,
  driver re-anchor).
- `as2_mavlink_gateway/test/test_target_filter.py` (10): routing table (own → AERIXIS, foreign
  ignored, broadcast only for emergency RTL/LAND) and the real `handle_message` against a fake
  node (foreign/broadcast ARM, TAKEOFF, AERIXIS land, pause, other drone's RTL → nothing sent, no ACK;
  own commands reach AERIXIS; COMMAND_INT emergency only; mission upload/clear and sticks need own ID).
  Gateway tests: 21 passed. Full rescue_ws suite: 290 passed.
- Built sequentially (`MAKEFLAGS=-j1`, `--parallel-workers 1`): `as2_mavlink_gateway`, then
  `as2_rescue_runtime`.

Not verified yet: SITL (PX4 LAND / RC mode switch mid-leg with AERIXIS core alive, then back to OFFBOARD);
the running SITL was not touched. The GCS's legacy single-drone buttons (ARM, takeoff, land, mode,
mission upload/stop in `aerixis_gcs/backend/server.py`) always address system 1, so with this filter they
reach only the drone whose `system_id` is 1 (before, every drone on the radio obeyed them).
If an AERIXIS land plugin that hands landing to PX4 (`land_plugin_platform`) is ever configured, its
PX4 LAND would read as a takeover; the rescue configs use `land_plugin_speed`.

## 2026-10-22 (evening): GCS swarm start page, toasts, emergency view, custom missions

Request: a drone start page that shows the whole swarm is ready to fly; camera only if the
mission uses it; flight data / errors / logs as small pop-ups; full-screen emergency with an RTL
or LAND choice (also a mission setting); own missions saved for later, built-ins never deletable;
a simple builder (sensors → mission type → features) that applies all nodes automatically with
full safety. GCS details: `aerixis_gcs/frontend/GUI-README.md` (custom_gcs is outside this repo).

- **Planner: feature spec → tree** (`as2_rescue_planner/features.py`): `feature_spec()` checks the
  operator's choices (camera, payload, type coverage/watch/track, detect, geotag, orbit, drop,
  resume, finish RTL/LAND, emergency RTL/LAND) with readable errors (e.g. detection needs the
  camera, drop needs payload + geotag); `custom_mission()` composes the tree inside the same
  mandatory shell as the built-ins (wait + SafetyGate VehicleHealthy, PeersFresh wait and
  SeparationSafe/PeersFresh gates in a fleet, RecoverThenFail with return/land recovery, end
  return/land + Disarm). Only node types the built-ins use; no new C++ nodes. Without camera (or
  detection off) no SetGimbalSearch / VisionHealthy / SetSearchArea / HumanDetected / ScanArea.
  `BUILTIN_FEATURES` expresses missions 1–5 as specs and `custom_mission` reproduces their XML
  byte for byte (tested), so "edit a copy" starts from the real mission. `describe()` /
  `requirements()` give the GCS its "what it will do" text and readiness needs.
  Watch + resume: no checkpoint; after a person ScanArea restarts and flies back to the planned
  station (Restation goal), the watch window restarts.
- `plan_mission`: `template: "custom"` + `features`; `emergency_action` (RTL|LAND) for every
  mission changes only the recovery branch (built-in XML unchanged with the default RTL);
  result carries `features` and `emergency_action`. `trees.py` gained `_end_steps/_recovery/...`
  helpers; built-in output verified identical before/after.
- Tests: `test_features.py` (10): built-in equivalence, rule errors, no camera nodes without
  camera, mandatory safety in every valid combination (single + fleet, ~200 trees), every tree
  passes `as2_mission_manager.validation.validate_xml` against the installed runner registry,
  KML plans pass `validate_route_bundle`, emergency setting only touches recovery.
  Full suite: 279 passed.
- **GCS** (custom_gcs): Readiness became **Swarm start** — fleet verdict "Whole swarm is ready to
  fly", per drone a pass/fail list by link (telemetry radio + per-system heartbeat, gateway &
  manager, AERIXIS nodes, FC: XRCE-DDS / PX4 arming checks / sensors / failsafe / battery, GNSS,
  mesh, camera only if the mission uses it, payload only if it drops, FC guardian) with the reason
  per failure; operator selects optional checks; old status cards kept. Data: existing polls only.
  Toasts for flight warnings/errors/AS2 log lines (bottom-right, setting in the bell), modal
  pop-ups removed for flight data. Full-screen **Emergency** view (abort, PX4 failsafe, link loss,
  guardian acting, AERIXIS core down, battery < 20 %, mission failure airborne, top-bar button): RTL / LAND
  per drone or all, mission setting pre-highlighted, ACK state shown; minimise → red banner.
  Server: `POST /api/emergency` → COMMAND_LONG 20/21 to component 1 per system ID, retried until
  COMMAND_ACK (accepted / refused / no-ack in `/api/state.emergency`); `GET /api/missions`,
  `POST /api/missions/{save,delete,describe}` (`mission_store.py`, `config/missions/*.json`,
  built-ins refused). Plan: built-ins (copy-to-edit), My missions (edit / copy / delete), 4-step
  builder, "On emergency RTL/LAND" per mission; Upload sends `emergency_action` in the stage.
  Guardian contract (agreed with the FC guardian session): RTL/LAND to component 1, ACK 0 accepted /
  2 on ground / 4 refused; guardian state from `links.guardian` or the gateway's `LINK|GUARDIAN|…`
  STATUSTEXT when AERIXIS core is silent (`/api/state.guardian`), `EMERGENCY|…` replies logged.

Verified: planner tests; GCS server on a separate port against fake gateways (RTL accepted,
refused MAV_RESULT 3, no-ack after 5 tries, one command per system, unknown drone refused);
packets classified RTL/LAND by the gateway's `protocol.emergency_action`; browser: start page
on live SITL data (flying drone → "not ready", reasons), builder save/plan via the API, emergency
view opened by the button and automatically from an injected abort + guardian state, banner.
SITL end-to-end (PX4 v1.14 + `DRONES=1 sitl_onboard.sh`, GCS restarted): Swarm start showed "Whole
swarm is ready to fly" (guardian ON_GROUND via poll and STATUSTEXT); a saved custom mission (no
camera, coverage, emergency LAND) planned from Plan (6 wp, 27 nodes), uploaded (guardian action
became LAND from the stage request) and started; at 8 m on a survey leg, Emergency → Land now:
ACK 0 after 8 ms on the first try, guardian EMERGENCY_ACTIVE (source gcs), PX4 LAND, disarmed
~15 s later; the view listed abort (external mode change), guardian active, mission failure.
Found and fixed: the "Before you leave" step guard (a modal) could cover the emergency view after
Start auto-navigates — the guard is now skipped during an emergency and for just-started drones.
Open (guardian session's follow-up): after an external mode change the BT keeps running, so
Reconcile is refused until the onboard stack restarts. Not yet: multi-drone emergency "all",
custom missions with camera features flown in SITL.

## 2026-10-22 (evening): FC guardian, GCS emergency path without AERIXIS, PX4 failsafe, fast Pi start

Request: if the AERIXIS brain stops, talk to the FC directly and RTL or LAND (emergency only); a GCS
emergency must work with AERIXIS core down; fast one-command start on the Pi 5. Guide:
`docs/RASPI5_ONBOARD_GUIDE.md` sections 2, 4a, 4b.

- **FC guardian** (`as2_rescue_runtime/fc_guardian.py`, decision core `guardian.py`, entry point
  `fc_guardian`): one per drone, rclpy + px4_msgs + the as2_msgs message only. Watches
  `platform/info` and `rescue/state`; armed + airborne + PX4 in OFFBOARD/HOLD + AERIXIS silent >
  `as2_timeout_s` (3 s) → `VEHICLE_CMD_NAV_RETURN_TO_LAUNCH` or `NAV_LAND` on `fmu/in/vehicle_command`,
  repeated every 1 s until PX4's nav_state changes, never again after that. Never on the ground,
  never against a pilot mode, not when PX4 already returns/lands, LAND if AERIXIS core was landing, RTL
  refused 5x → LAND. Clear states + reasons on `fc_guardian/state` (2 Hz) and in the log.
  PX4 v1.14 does not bridge `vehicle_command_ack` / `vehicle_land_detected`: confirmation is the
  nav_state change; airborne = armed + `takeoff_time` + height above the disarmed ground level
  (both topics are used when a PX4 build bridges them).
- **Emergency action RTL/LAND**: parameter `emergency_action` (settable in flight), latched topic
  `fc_guardian/set_action`, Pi setting `emergency_action` (GUI Safety tab / `AS2_EMERGENCY_ACTION`),
  per-mission `"emergency_action"` in the mission-manager stage request (manager hands it over
  at start). Mission-manager status poll gains `links.guardian`. GCS UI: separate session.
- **GCS emergency without AERIXIS** (`as2_mavlink_gateway`): COMMAND_LONG `NAV_RETURN_TO_LAUNCH`,
  `NAV_LAND` to the autopilot component (1) or 0, and `DO_SET_MODE` AUTO/RTL|LAND go to the guardian
  (`fc_guardian/request`), for one drone or all (`target_system` 0); ACK ACCEPTED/DENIED/FAILED;
  `LINK|GUARDIAN|...` and `EMERGENCY|...` STATUSTEXT. NAV_LAND to component 190 is unchanged (AERIXIS
  land); no other bridge logic changed. Before this, `DO_SET_MODE` RTL/LAND fell into the
  `drone.manual()` branch. Commands for another system ID are now ignored for these three commands
  only (other COMMAND_LONGs are still not filtered by target — see open items; fixed in the
  "external mode change" section above).
- **PX4 failsafe layer**: `aerixis/onboard_tools/px4_failsafe_params.py` sets `COM_OBL_RC_ACT` (3 RTL /
  4 LAND) and `COM_OF_LOSS_T` via MAVLink (hardware, FC USB) or `px4-param` (SITL), and prints
  `NAV_DLL_ACT`, RC-loss and RTL parameters; `sitl_onboard.sh` runs it per instance
  (`EMERGENCY_ACTION`) and starts a guardian per drone.
- **AERIXIS PX4 platform** (`aerixis/flight_controller/as2_platform_pixhawk`, C++; on top of the earlier local changes in
  that file): no setpoints to PX4 while armed outside OFFBOARD after having been in it (heartbeat
  only). See the SITL finding below.
- **Fast Pi start**: `aerixis/onboard_tools/as2_pi.sh start|install|up|down|status|logs|failsafe`;
  systemd units in `rescue_ws/systemd/` (`as2-fc-link`, `as2-fc-guardian` with `Type=notify` + 3 s
  watchdog + cores 0–1, `as2-onboard`, `as2-rescue.target`); `as2_onboard_service.py` gains the
  `guardian` link (restart 1–2 s, in the healthcheck), `run --only/--skip`, `exec NAME`, start gaps
  0.5–4 s instead of 2–14 s; `onboard_links.ros_run()` execs installed programs directly (0.13 s
  less per link on the laptop). Pi GUI starts the guardian with the FC link.

Verified (software only):
- 27 guardian tests (`test_fc_guardian.py`): AERIXIS core alive/dead, ground/airborne, RTL vs LAND, retries,
  RTL→LAND fallback, no double action, pilot takeover, PX4 failsafe first, GCS repeat/escalation,
  stand-down and re-arm, plus two ROS node tests. Gateway routing tests (`test_emergency.py`, 6).
  Manager option test. Full rescue_ws suite: 279 passed.
- Isolated end-to-end (ROS domain 77, fake PX4 topics, real gateway + guardian, pymavlink GCS):
  RTL on the ground → DENIED; RTL for another system ID → ignored; LAND to all → ACCEPTED and
  `NAV_LAND` sent; AERIXIS land via component 190 → guardian untouched; AERIXIS killed in the air → RTL
  2.04 s later (timeout 2 s), stopped after PX4 confirmed.
- Guardian under systemd (user unit, `Type=notify`, `WatchdogSec=3`): ready, 0 restarts.
- `systemd-analyze verify` of the units: clean.

PX4 SITL v1.14.3, one x500, mission human_geotag_resume at 12 m (`sitl_onboard.sh`):
- `px4_failsafe_params.py --sitl-instance 0`: COM_OBL_RC_ACT=3, COM_OF_LOSS_T=1.0 confirmed.
- Normal mission: guardian MONITORING through AERIXIS's own RTL and land, no action (correct).
- A: PX4 failsafe set to Hold, whole AERIXIS onboard launch SIGKILLed in the air → PX4 HOLD after 1 s →
  guardian `RTL (platform/info silent > 3 s)` once, ~3 s after the kill → PX4 RTL → landed, disarmed,
  guardian ON_GROUND.
- C: only `rescue_runtime` killed (platform alive, PX4 stays OFFBOARD — PX4's failsafe cannot see
  this) → guardian RTL once, 3 s after the kill → PX4 RTL.
- D: AERIXIS core alive, mission running, GCS COMMAND_LONG over the gateway: RTL for system 2 → ignored (no
  ACK); LAND to system 1 component 1 → ACK ACCEPTED in 0.04 s, PX4 LAND from 12.5 m, repeat → ACK,
  no second command.
- **Found in D, fixed in AERIXIS's PX4 platform** (`aerixis/flight_controller/as2_platform_pixhawk/src/pixhawk_platform.cpp`
  `sendCommand()`): after PX4 left OFFBOARD, the platform kept streaming trajectory setpoints
  (~58 Hz, here the still-running GoTo's velocity). PX4 v1.14's uXRCE bridge writes them into the
  same uORB topics PX4's own RTL/LAND/position modes use: the GCS LAND touched down but PX4's land
  detector never declared landed, so it stayed armed until AERIXIS core was stopped (then it disarmed at
  once). This affects every non-AS2 mode with AERIXIS core alive (RC pilot, GCS/guardian RTL/LAND, PX4
  failsafe). Now the platform sends only the offboard heartbeat (no setpoints) while armed and
  PX4 is not in OFFBOARD after having been in it, so a deliberate switch back still works.
  Re-test after the fix (rebuilt `as2_platform_pixhawk`): GCS LAND from 12.4 m with AERIXIS core alive →
  landed and **disarmed 14 s** after the command; a full normal mission still ends SUCCESS
  (takeoff, survey, AERIXIS RTL, land, disarm) with the guardian never acting.

Not verified yet: the MAVLink path of `px4_failsafe_params.py`; real Pi/FC; `ROS_LOCALHOST_ONLY=1`
with the XRCE agent (left opt-in). Follow-up: the rescue runtime keeps its operation (GoTo) after
PX4 leaves OFFBOARD and the BT fails, so a later switch back to OFFBOARD would resume the old leg;
it should abort on an external mode change. (Fixed: see "external mode change" above.)
Pre-existing, not from this change: `as2_mavlink_gateway/test/test_protocol.py` expects `go_to` but
the gateway emits `trajectory_generation`; the gateway does not filter other COMMAND_LONGs (ARM,
TAKEOFF…) by `target_system` on a shared radio (both fixed above); gateway start takes ~8 s (AERIXIS
behaviour waits).

## 2026-10-22 (later still): mission 2 watch keeps working next to a peer's orbit

Fixes the open point of SITL run 2 below (drone1's station lay inside drone0's orbit; flying
there tripped the separation gate and drone1 returned without watching). The separation gate is
unchanged and as strict as before; the watch now avoids walking into it. Python only, no BT/C++
or GCS<->AERIXIS bridge change.

- **Keep-out zones** (`swarm_agent`, `swarm/status.keep_out`): around each peer a circle as wide as
  the gate margin (minimum separation + both GNSS sigmas + peer speed x (frame age + one period))
  plus `keep_out_buffer_m` (3 m); around each peer's claimed person the orbit radius plus the same.
  Claims now carry the orbit radius (`r`, whole metres) in the mesh frame (still <= 2 LoRa frames).
  Horizontal circles: a point outside a zone is outside the gate's 3-D margin.
- **Planned stations to move to** (`as2_rescue_planner/watch.py`): for each drone up to 8 alternates
  along its own lanes (inset 5 m from the boundary, spread out) plus the other drones' planned
  stations. They travel in the tree (ScanArea `pose`, `segment_id`, `area` ports — existing generic
  ports) so the XML checksum binds them; `validate_route_bundle` checks the ScanArea station equals
  the staged waypoint and every listed station is inside the region.
- **Route approval**: new route operation `Restation` in `route_node`. Approved only if the goal is a
  station listed in the staged tree, at the station height, and the leg passes the normal region /
  entry-transit / corridor rules. Each re-station leg has its own command id.
- **Station leg**: the mission-2 station `SurveyWaypoint` (segment `*_station`) stops short (hover)
  when a peer's *orbit* zone covers the station or the way there, and ends SUCCESS with
  `STATION_BLOCKED: ...`; the segment is not recorded as completed. The existing separation check
  runs first, as before.
- **ScanArea**: if the watch is not at its planned station, or an orbit zone covers its station, it
  picks a station in this order: planned station; the planned station of a peer busy with a person
  (that share is unwatched); nearest clear own alternate. A station must clear every zone by 3 m more
  (no flip-flop); a leg may never enter a zone, and from inside one may only move outward. A
  preferred station whose leg a peer aircraft is crossing is waited for up to 20 s. Legs are flown
  at the mission speed (0.3..2 m/s) facing the way; the remaining leg is re-checked every tick and
  the aircraft stops short if a zone moves onto it. Separation lost while flying a leg fails the
  watch (same rule as SurveyWaypoint); a leg not yet started is simply not started. If no station
  is clear the drone holds where it is (outside the zones) and keeps sweeping; it resumes when a
  claim is released. Total time without a station is bounded (`WATCH_HOLD_S` = 240 s), then
  `WATCH_BLOCKED` → the normal recovery return and land.
- **Handled people**: after OrbitTarget/ReleaseTargetLock the person's position is kept
  (`rescue/state.handled`) and sent with the geotags, so neither this drone (new tracker label)
  nor a peer takes the same person again once the claim is gone.
- **Shown**: `rescue/state.watch` {state, note, station, planned}; runtime log line
  `Watch <state>: <note>`; GCS drone card "Now" row, e.g. `watch re-stationed (peer orbit nearby):
  station of drone0 (busy with a person)` or `no clear watch station: holding ...`.
- Tests: `as2_rescue_runtime/test/test_watch_restation.py` (23: zones, choice order, passing-peer
  wait, never entering a zone with the vehicle following the commands, stop short and resume,
  hold-and-resume, bounded wait, route refusal, separation loss, single drone unchanged, handled
  person), `test_plumbing.py` RestationRouteTests (3, ROS), planner tests (4). Suite 176 passed.
  Packages build.
- **2-drone SITL run 3** (mission 2, same KML and people A (6,-28), B (-5,16), `mission_cli.py run
  --template human_orbit --fleet drone0,drone1` on both managers): both **SUCCESS**. drone0 claimed
  B (with `r` = 10 over the compact mesh frame) and orbited it; drone1 saw A from its launch point
  and orbited A. Each person was orbited by exactly one drone; minimum spacing while both were
  airborne 20.4 m; separation never reported unsafe. Keep-out zones in swarm/status matched the
  peer (~16 m) and the peer's orbit (~26 m around the other person). drone0 published B as handled
  after the orbit. The re-station path itself was **not triggered** in this run (timing: drone1
  found A before its station leg); it is covered by the unit tests above, not yet by SITL.
- Trade-offs: a drone may watch a busy peer's share instead of its own (deliberate: mission 2 gives
  each drone one response, so the peer's share is otherwise unwatched for the rest of the mission).
  Only mission 2 station legs stop short; coverage legs of missions 3-5 still rely on the gate.
  Zones need the peers' frames: with stale mesh data the watch holds instead of moving.

## 2026-10-22 (later): person de-confliction across the fleet

Two drones must never respond to the same person. Added in the onboard runtime (Python only;
no BT/C++ or GCS<->AERIXIS bridge change):

- **Claim**: when a vision op binds a person (`VisionOps.bind_label`: TrackTarget, OrbitTarget,
  ApproachOverhead) the runtime claims them: label, start time, estimated plan-frame x,y (kept
  current while locked). Published in `rescue/state.claim`; `swarm_agent` puts it (and the last 4
  geotags as x,y) in its existing mesh peer frame (`swarm/peer_tx`, ~2 compressed LoRa frames, no
  new message kind, `mesh_bridge.py` unchanged). Released on ReleaseTargetLock, CompleteRescue,
  ReturnToLaunch/ManagedLand/RequestRecovery, mission change and ground reconcile.
- **Expiry**: a peer's claim lives while the peer keeps repeating it (5 Hz UDP, ~1 Hz LoRa) and expires
  3 s (`claim_ttl_s`) after the last frame carrying it; a newer frame without it releases it at once.
  Peers' claims and geotags come back in `swarm/status` (`peer_claims`, `peer_tags`, `person_claim`).
- **Exclusion**: `HumanDetected` is false for a person within 8 m (`claim_exclusion_radius_m`) of a
  peer's live claim, or within 6 m of a peer's geotag (missions 3/4). Housekeeping now also releases
  such a lock and looks away while watching/covering (ScanArea, SurveyWaypoint, ResumeCoverage) —
  before, an excluded person stayed locked during ScanArea and blocked new detections.
- **Tie-break**: two claims on the same person started within 2 s (`CLAIM_TIE_WINDOW_S`) → the lower
  drone ID keeps the person; otherwise the earlier claim keeps it. Both drones compare the same two
  start times, so exactly one keeps it even with clock skew. The other gives way: ApproachOverhead
  fails `YIELDED` (missions 3/4 resume coverage); TrackTarget/OrbitTarget move to where the response
  began, pushed out of the peer's orbit (radius + 10 m), sweep yaw and take the next unclaimed person
  (up to 120 s, then fail → normal return). Shown in `rescue/state.yielded`.
- **GCS**: drone card "Now" row shows `responding to L1 (claimed)` or `L1 left to drone0`
  (`aerixis_gcs/frontend/shared/ui/js/dronecard.js`); observer `links.swarm` carries `person_claim`/`peer_claims`.
- Trade-offs: two different people closer than 8 m count as one (one is left for the next pass);
  a claim without a range estimate (gimbal near horizon) cannot be matched by peers; claims are
  in memory only (a runtime restart drops it). Tracker labels are per drone, so matching is by
  position, never by label.
- Tests: `as2_rescue_runtime/test/test_person_claims.py` (17: claim publish/expiry/release, frame size, centred-estimate gate, detection hold,
  peer-claim and peer-geotag exclusion, tie-break both ways, give-way motion and re-acquire, bounded
  search). Full suite 145 passed. Packages build.
- **Identity decisions need a centred person**: the range estimate is where the gimbal points; on the
  first ticks of a new selection the gimbal still points at the search attitude. Search-area,
  geotag and claim decisions (HumanDetected, housekeeping, the claim position) now use the estimate
  only when the image error is within 0.2 (`CENTRED`). A detection just accepted is not released by
  housekeeping for 5 s (`DETECTION_HOLD_S`) or until the response binds it.
- **2-drone SITL run 1** (mission 2, KML 100x80 m, people A (6,-28), B (-5,16)): drone0 locked B
  from the ground, claimed it at bind and orbited it; drone1 (which also had B locked) released B
  as soon as the claim arrived. No sample had both drones orbiting the same person (the 10-22
  double orbit did not recur). Defect found: 3 s later drone1's tracker re-selected B; the
  uncentred first-tick estimate put B > 8 m from the claim → HumanDetected → housekeeping (no op
  active between PauseCoverage and OrbitTarget) released B with the correct estimate →
  `OrbitTarget failed: No locked person` → drone1 returned without orbiting A. Fixed by the two
  points above; 17 claim tests, full suite 145 passed.
- **2-drone SITL run 2** (with the fix, started with `mission_cli.py run --template human_orbit
  --fleet drone0,drone1` on both managers): drone0 claimed B and orbited it, SUCCESS. drone1 released
  B as soon as the claim arrived; when its tracker re-selected B (new label) 3 s later it was **not**
  taken as a detection (run-1 defect gone). No sample with both drones on the same person.
  drone1 then failed its watch with `Peer freshness/separation unavailable`: its planned station
  (0,20) is 5 m from B, inside drone0's 10 m orbit; closing to 14 m tripped the existing
  separation gate → recovery → return and land (safe, but drone1 never watched; person A was not
  orbited). **Open**: when a peer's claimed orbit overlaps this drone's station, re-station (or hold
  and wait for the gate) instead of failing the mission; the planner does not know where people are. → addressed in the section above.

## 2026-10-22 (later): Pi 5 onboard Docker image, mesh requirement check, maps

- **Pi 5 onboard image** (`docker/raspberrypi5/`): `Dockerfile.onboard` builds only the 13 AERIXIS packages an
  aircraft runs + the rescue overlay + Micro XRCE-DDS agent 2.4.2; the A8 tracker gets its own Python
  environment (`A8_TRACKER_PYTHON`) so ROS keeps its numpy. `compose.yaml` (host network, serial devices
  only, volume `/data`, restart unless-stopped), `onboard.env.example`, `setup_pi5.sh` (UART, permissions,
  build, start), README. The container runs `as2_onboard_service.py`: the same link commands as the Pi GUI
  (now shared in `aerixis/onboard_tools/onboard_links.py`), supervised with back-off, waits for unplugged
  radios, prints the GCS pairing token, healthcheck via `status`.
- **Mesh requirement**: `aerixis/onboard_tools/mesh_check.py budget|live`. Swarm gates need peers <= 1 s old
  (~2 updates/s per aircraft). A responding drone's peer frame needed 2 radio frames (only 1 update/s at
  the serial bridge's 2 frames/s) — fixed with a compact wire form (`swarm.compact_peer/expand_peer`,
  backwards compatible) and rounded values: now 1 frame (~190-255 B on air). Hardware rule: LoRa air rate
  >= 19.2 kbps for 2 aircraft, >= 62.5 kbps for 3-5 (2.4 / 9.6 kbps defaults are too slow), or IP mesh.
  SITL UDP mesh live check: PASS (peers fresh 100 %, max age 0.24 s).
- **Image verified (amd64 build of the same Dockerfile, 3.7 GB)**: container as drone0 against PX4 SITL;
  GCS added it with the container's own pairing token over MAVLink (CONNECTED, tree uploaded and validated
  onboard, started); single-drone mission 2 (watch station, orbit, RTL, land) SUCCESS. Rebuild after a
  rescue-only change: ~8 min (AERIXIS layers cached). Not yet built on an actual Pi 5 (arm64): pip wheels for
  ncnn / opencv-contrib-headless aarch64 are expected but unverified.
- Bugs found by that test and fixed: `ros2 launch` rejects empty `fmu_prefix:=""`/`fc_mavlink_url:=""`
  (AERIXIS never started with the Pi default prefix); SITL launcher watchdog killed PX4 when Gazebo started
  slower than 3 s; planning included offline aircraft, so fleet trees waited forever for a mesh peer (Plan now
  uses only aircraft that answer). The laptop suspended twice (10:52, 11:53), which dropped internet and SITL.
- **Maps**: Street / Satellite / Hybrid (Esri imagery + labels), live GCS location (browser geolocation),
  maps open on the operator's last location (India) instead of PX4's default; drone markers/trails in their
  card colour. SITL can fly anywhere: `SITL_HOME="lat,lon,alt"` for `3_launch_simulation.sh` and
  `sitl_onboard.sh` (PX4 `SIM_GZ_HOME_*`). SITL gateways moved to UDP 14570+.

## 2026-10-22 update: GCS redesign, low-bandwidth radio, FC health, multi-drone SITL

Verified in SITL with **two drones** (PX4 x2 + Gazebo, AERIXIS x2, mesh, radio hub), driven entirely from the GCS:
mission 2 (orbit) planned from a 100x80 m KML, uploaded and started for both; each detected a person inside the
area, orbited at ~8 m for 1 lap, returned and landed — both SUCCESS. 128 rescue tests pass (the ROS bridge test
can time out while SITL loads the laptop).

- **Radio**: idle link load for 2 drones 49 KB/s → 1.7 KB/s. Delta status polls (`status_delta.py`, merged by the
  GCS), adaptive poll rate, gateway position telemetry fixed (an exception made it send at 20 Hz instead of 5) and
  set to 2 Hz, ROS log relay scoped to the drone's own nodes and rate-limited, repeated log lines folded,
  compact planner XML.
- **FC health** (`fc_health` node, `fc/health`): GNSS fix/satellites/HDOP/jamming, PX4 arming/mode/preflight,
  failsafe flags; optional read-only MAVLink tap (`fc_mavlink_url`, Pi: FC USB `/dev/ttyACM0`) for unhealthy
  sensors (MAG/GPS/ACCEL…) and PX4 STATUSTEXT warnings (e.g. compass). Shown on every drone card.
- **Mission 2 (orbit)**: no survey lanes — one watch station per drone (`ScanArea`: hold + yaw sweep); every vision
  mission now loads the KML polygon (`SetSearchArea`) so people outside the area are ignored.
- **Estimator origin**: a provisional origin from GNSS until a plan is staged (stops TF error floods), then the
  plan origin is applied on the ground (raw_odometry accepts an origin change; route_node only does it disarmed).
  A new KML no longer needs an AERIXIS core restart.
- **Runtime fixes**: command freshness window 1 s → 3 s (late valid commands failed missions under load);
  take-off waits for a fresh position before recording home (crashed with stale evidence); return-to-launch keeps
  yaw (path-facing turn while accelerating out of an orbit tripped the stability monitor); failure reasons are
  logged by the runtime and shown in the GCS.
- **Multi-drone SITL**: `launch/3_launch_simulation.sh N` (20 m apart) + `DRONES=N sitl_onboard.sh`; GCS "Add simulated
  aircraft" button.

**Open / next**: (1) ~~person de-confliction between drones~~ — implemented, see the section above. (2) Real
hardware validation. (3) Pi 5 Docker packaging.

## 2026-10-21 update: A8 tracker, five missions, Pi 5 GUI, SITL-verified

### What was added
| Area | What exists |
|---|---|
| A8 tracker in AERIXIS | `aerixis/camera_tracking/as2_a8_tracker`: your multilock1 tracker vendored unchanged except a small `as2_link.py` hook (gimbal attitude read-back, release/suppress/set-attitude commands on UDP 9091). ROS bridge publishes `vision/target`, `gimbal/state`, `perception/tracks`, `camera/health`; `vision/command` goes back to the tracker. Modes: `preview`, `track`, `sim` (SITL camera/gimbal simulator). Original 54 tracker tests still pass. |
| New BT actions | `TrackTarget`, `ApproachOverhead`, `OrbitTarget`, `GeotagOverhead`, `DropPayload`, `ReleaseTargetLock`, `SetGimbalSearch`, `ReturnToLaunch` |
| New BT conditions | `HumanDetected`, `TargetLocked`, `OverheadTarget`, `PayloadAvailable`, `VisionHealthy`, `FlightAvailable` (113 node types registered) |
| Five missions (planner templates, auto-generated per drone from the KML) | 1 `human_track_rtl` · 2 `human_orbit` · 3 `human_geotag_resume` (default) · 4 `human_geotag_drop_resume` · 5 `swarm_coverage` |
| GCS | Mission dropdown (5 rescue missions first, default remembered), trees generated automatically when a KML is loaded or the mission type changes, first tree previewed, "Assign all drones" |
| Pi 5 GUI | `aerixis/onboard_tools/as2_pi_launcher.py` (run `run_pi_launcher.sh`): GCS telemetry (serial port list + baud or UDP), mesh (LoRa serial or IP mesh/base station with fleet passphrase), Micro XRCE-DDS (UART/UDP), Start AERIXIS (core + rescue + logger + mission manager), camera (off/detect/track/sim), safety profile tab, live status tab, pairing token |
| Onboard bring-up | `ros2 launch as2_rescue_runtime onboard.launch.py` (GNSS estimator, PID controller with tuned gains, behaviours, rescue nodes, track logger) |
| GPS frame | Route node writes the staged KML plan origin into the AERIXIS estimator (`set_origin`) on the ground and verifies it on every leg — no manual origin entry |
| Logging | Track log JSONL: operations, gimbal aim, guidance samples (gimbal yaw/pitch + aircraft position/speed while steering to nadir), geotags, payload outcomes |
| SITL test | `aerixis/onboard_tools/sitl_mission_test.sh <mission>` — PX4 SITL + full stack + simulated A8 + mission manager + mission |

### Verified in PX4 SITL (v1.14.3, headless Gazebo, sample_field_mission.kml)
| Mission | Result |
|---|---|
| 1 Track & RTL | SUCCESS: search → lock → hold & face person → person hidden → return to launch → land |
| 2 Orbit | SUCCESS: one lap at 8.0–8.2 m radius, 355° swept, gimbal locked (pitch −48..−56°) → RTL → land |
| 3 Geotag & resume | SUCCESS: two people geotagged ~0.3 m from truth, lock released, coverage resumed, full survey, RTL, land |
| 4 Geotag + drop | SUCCESS: payload command sent once over person 1 at nadir (`COMMAND_SENT_UNVERIFIED`), person 2 geotagged only |
| 5 Swarm coverage | SUCCESS (single aircraft; two-drone separation correctly rejected for the 26×28 m sample area) |

### Defects found by SITL and fixed (all would have broken real flights)
1. Track logger could never start (`self.handle` clashes with rclpy; `_aim()` missing argument).
2. PX4 v1.14 does not bridge `battery_status` over uXRCE-DDS → vehicle never "healthy". Now falls back to PX4 `failsafe_flags` battery warning.
3. AERIXIS platform pauses all topics ~0.5 s while arming → readiness dropped and takeoff failed. Vehicle evidence now tolerates 1 s; takeoff/land wait 3 s.
4. PID controller started with all-zero gains (packaged default) → no mode could be set. Onboard launch now ships the px4_vision tuning.
5. Swarm agent read `self_localization/odom`, which AERIXIS never publishes → `PeersFresh` always false. Now uses pose/twist + GNSS sigma.
6. Detection could not interrupt a running waypoint (pause rejected) → now preempts coverage.
7. Yaw turns and take-off acceleration were treated as instability. Now roll/pitch rate only, 30° tilt, and instability must persist 0.5 s.
8. Resume point taken from a measured corner position 3 cm outside the area → resume blocked forever. Now projected onto the planned lane.
9. Lane ends on the boundary + normal overshoot revoked route approval mid-leg → approved legs now only require a 3 m corridor.
10. Launch points outside the KML area could never enter it → one straight entry leg allowed if it crosses no hole/no-fly zone (≤500 m).
11. First DDS service response can be lost by a fresh BT runner → Offboard/Arm retried.
12. Geotagged person was immediately auto-released before the drop; gimbal stayed staring at an excluded person; release raced the payload authority. All fixed.
13. Mission-manager reconcile did not clear the rescue runtime's latched abort → now clears both on the ground.

### 2026-10-21 (later): new GCS interface and fixes found while flying it
- New 6-step GCS interface (Connect → Readiness → Plan → Upload & start → Live → Logs), light/dark, see `aerixis_gcs/frontend/GUI-README.md`. Classic UI kept as `classic.html`.
- Mission 3 started from the new GUI in SITL: SUCCESS, both people geotagged within ~0.5 m.
- Fixed: GCS MAVLink receive loop fell behind the gateway (status timeouts); route-bundle checksum broke after the browser's JSON round trip (15.0 → 15), so no KML plan from the GUI could be staged; AERIXIS GPS estimator anchored the frame without subtracting the PX4 local position (frame shifted by however far the drone moved since PX4 boot) and could crash on `set_origin` before a GPS fix; survey legs kept the take-off yaw so the camera looked backwards on return lanes (now path-facing); geotag exclusion zone reduced 15 → 6 m with a 3 m duplicate check.

### Still open — must not be represented as complete
1. **Real hardware:** no A8 gimbal/stream on the aircraft, no servo, no Pi thermal run. Bench-check gimbal yaw sign (`gimbal_yaw_sign` on the bridge), attitude feedback and `set_attitude` (CMD 0x0E) with the real A8 firmware.
2. **Ground model:** range to the person assumes flat ground at take-off height; overhead check itself does not.
3. **Overhead drop** stays physically risky: verify package mass, height envelope and release latency with inert payloads before setting `overhead_verified`.
4. **Multi-drone SITL** not yet run (only one PX4 instance tested); LoRa/IP mesh not measured on radios.
5. **GCS radio path** (laptop → SiK radio → gateway → onboard manager) not re-tested in this update; missions were staged over loopback.
6. **GCS UI** not checked in a browser in this update (JS syntax-checked and API tested).

## Earlier status (2026-10-17)

## Deployment topology this design assumes

- **Laptop:** the custom GCS only (`/home/prince/aerixis_gcs`). It plans missions, uploads
  them, and monitors. It has no AERIXIS installation and no ROS graph.
- **Onboard computer (Raspberry Pi 5 16 GB):** all of AERIXIS, the rescue runtime, perception,
  the mission manager, and the mesh radio bridge.
- **Laptop ↔ onboard:** long-range telemetry only (SiK / RFD900x serial, or a MAVLink
  relay), and optionally HTTPS over an SSH tunnel. Never a shared ROS domain.
- **Onboard ↔ onboard:** a separate drone-to-drone mesh (UART LoRa modem or IP mesh).
  It is not connected to the laptop GCS by design.
- **A8 mini:** Ethernet at `192.168.144.25`, RTSP `rtsp://192.168.144.25:8554/main.264`,
  Pi interface addressed `192.168.144.20/24`.
- **Payload:** servo on a flight-controller AUX output; **no load/latch sensor**, so the
  operator confirms loading before takeoff and every drop is reported as
  `COMMAND_SENT_UNVERIFIED`.
- **Delivery geometry:** you chose **directly over the person**. This is implemented as an
  explicit per-mission opt-in with its own gates (see below), not as a default.

## Built and passing software tests

| Area | What exists | Evidence |
|---|---|---|
| KML planning | `as2_rescue_planner`: ring validation, self-intersection rejection, holes, exclusions, altitude semantics, boustrophedon coverage, endurance/reserve partition, per-drone bundles with checksums, per-drone BT XML | 45 tests pass |
| Planner CLI | `plan_fleet` with `--output-dir`, template, altitude, spacing, heading, corridor | End-to-end run produced 2 drone bundles + XML + manifest |
| GCS planning | `/api/plan/kml`, `/api/plan/status`, `planner_bridge.py`, fleet planner panel in Mission Designer | Plans the supplied sample KML into 2 matching XML/bundle pairs |
| Route approval | `rescue/route` publisher bound to the exact requested command, command/pose match, region containment, origin match | Part of 17 plumbing tests |
| Surface estimate | `rescue/surface` publisher; fixed / operator / range sources; unverified never yields a usable elevation | Part of 17 plumbing tests |
| Camera transform | measured world→optical TF at image timestamp; nadir = optical +Z on world −Z; calibration gate | Rotation verified orthonormal and right-handed at 48 angle combinations |
| Delivery zone | `delivery/zone` from calibrated fix + explicit policy (beside or overhead) | Node builds, policy enforced by safety model |
| Overhead drop | `safety.py` overhead mode: verified envelope, mission authorization, nadir, centring, AGL bounds, horizontal alignment | Runtime core tests pass |
| Operator payload | preflight load confirmation bound to the mission; drop reported as unverified | Runtime core tests pass |
| Rescue runtime | 99 registered BT node types (was 96); `ReportPayloadOutcome`, `CenteredOnTarget`, `PayloadOperatorConfirmed` added | Catalog export confirms 99 |
| Pi launcher | `aerixis/onboard_tools/as2_pi_launcher.py` — GCS link, mesh link, FC link, camera mode | Written; not yet exercised on a Pi |
| Track log | `track_logger.py` — JSONL flight log of gimbal aim, track acquire/loss, geotag, aircraft pose; size-capped rotation | Written; not yet run against live ROS |
| Overlay build | `as2_rescue_planner`, `as2_rescue_runtime`, `as2_mission_manager`, `as2_rescue_perception` all build | `colcon build` finished 4 packages |

**Total: 96 tests passing** across planner (45), runtime core (21), plumbing (17), radio RPC (1),
driver (2), mission manager (9), observer (1).

## Defects found and fixed during the audit

1. **Circular package dependency** — planner imported runtime templates while runtime imported
   the planner. Would have broken `colcon` ordering. Trees moved to `as2_rescue_planner.trees`;
   runtime `templates.py` is now a re-export. Planner depends on nothing.
2. **Planner rejected the supplied sample KML** — it refused any document containing `Point`
   waypoints. Points are now collected as reference markers; `LineString`/`Model` still rejected.
3. **Offset drop mode broken** — `person_clearance_m` measured from the person, not from the
   aircraft, so the 5 m offset actually released over the recipient. Now offset from the fix.
4. **Weighted partition silently dropped aircraft** — a band that rounded to zero lanes vanished.
   Now reported in `unassigned` with a reason.
5. **Boundary rounding rejected valid surveys** — millimetre-rounded waypoints fell outside the
   exact region. Containment now allows a 1 mm tolerance.
6. **GCS planner import used a hardcoded path** — would fail as soon as AERIXIS left the laptop.
   Now searched via `AS2_RESCUE_SRC`, an installed package, or conventional locations.
7. **Catalog builder hardcoded the GCS path** and crashed the whole export. Now configurable
   via `AS2_GCS_WEB`, skips with a warning if absent.
8. **CLI default speed (5 m/s) exceeded its own 2 m/s limit**, and a missing altitude raised
   `TypeError`. Both fixed with clear errors.

## 2026-11-18 — Pre-flight bug sweep (telemetry, onboard image, GCS)

Live Pi logs, all test suites and two full SITL missions (PX4 1.16: human_geotag_resume and
human_geotag_drop_resume, both SUCCESS: take-off, 2 overhead geotags, 1 payload drop at nadir+centred, RTL, land).

Fixed in the GCS (aerixis_gcs, not a git repo; backups `*.before_radio_reopen_20261118`, `*.before_resend_20261118`):
- Link thread could die (TypeError when "Close" raced a read) -> GCS never read the radio again. Loop is now crash-proof.
- Strict pymavlink decoder fell behind for good after damaged bytes -> resyncing frame reader (31 vs 7 frames on a real capture).
- Serial write had no timeout -> blocked forever when the radio stopped taking data. 0.3 s timeout, drop writes 1 s.
- No reopen after a USB drop (radio came back as ttyUSB1). Reopens the SAME radio by its /dev/serial/by-id name only.
- Radio RPC sent each request once; one lost chunk failed Start/Cancel/Upload after 25 s. Same-request resend until the
  deadline; RadioRelay's reply cache keeps every command exactly-once (tests/test_radio_resend.py).
- Misleading "Default mode: OFFBOARD" start-up log line.

Fixed onboard (image pi5-v1.1.7-quick10 on the Pi; rollback tag quick9):
- Gateway 29 % -> 19 % of a core: 12.5 Hz pose/twist streams (rescue/in/*_slow), 25 Hz poll (4 reply frames), 10 Hz output.
- Runtime failsafe_flags probe asked under /fmu and /<drone>/fmu; the unanswered one warned "no answer ... fallback"
  20 s later and kept asking. Probe cancel() once one prefix answers (test_px4_compat TwoPrefixes).
- "SurveyWaypoint failed: PREEMPTED by ..." (normal hand-over to a detection) logged at WARN and relayed to the GCS:
  now INFO "handed over to ...".

Prepared, needs the user's sudo on the Pi: docker/raspberrypi5/install_time_hold_pi.sh (Pi has no RTC; the clock
jumped +10 min after the stack started; a jump in flight can age fresh FC data -> readiness lost -> abort).

Not software (must be fixed before flight): Pi supply 4.84-4.99 V, firmware sees a 900 mA non-PD source, 6
power-on resets on 2026-11-18 (power_reset=0); A8 gimbal "motors not responding" at start-up (tracker exits, retries
every 40 s); PX4 preflight FAIL / RTL while disarmed indoors (no GPS fix). Known minor: a8_tracker_bridge needs
SIGKILL on camera restarts under Pi load (exits in 0.3 s on the laptop).

## 2026-11-18 (late) — "Mission manager connects, then disconnects" over the radio

Pi image pi5-v1.1.7-quick13 (quick10 + 11 relay repeats identical reply frames, 12 gateway paces reply frames
0.1 s on a radio, 13 gateway reopens the radio after a USB drop). Causes found, in order of impact:
1. GCS fleet.py: ONE missed status poll set the aircraft to ERROR and stopped polling it for 15 s. Now it stays
   CONNECTED (STALE after 6 s) through 2 misses; ERROR + 15 s back-off only after 3 in a row (tests/test_fleet_misses.py).
2. Onboard gateway never reopened the radio after it dropped off the Pi's USB (came back as ttyUSB1): deaf until a
   restart, 25 error lines/s. Now pymavlink autoreconnect + _radio_lost() reopen by the by-id path (test_radio_reopen.py).
3. Lost reply chunks could not be filled: RadioRelay re-encoded repeats (new transfer id). Now it repeats the same
   frames and the GCS merges them; GCS resends on a stalled reply (1.5 s) and a lost status request once (2.5 s);
   status limit 9 s, a silent aircraft still frees the radio after ~5.5 s.
Measured after the fixes: GCS showed CONNECTED for 2 min (2 short STALE samples), 19/20 polls OK. Direct radio
tests: small frames ~100 %, 262-byte reply frames 14-15/15. Root hardware issue unchanged: Pi supply 4.84-5.15 V on
a 900 mA non-PD source; the Pi's radio USB chip timed out (22:31) and dropped off USB (22:37).
Range (outdoors failed, 2-10 m hall worked): each radio status was ~1300 B compressed = 8 chunks, all needed.
quick14: mission manager sends ros.links only when its stable part changes (links_key cursor 'lk', live values
age_s/hdop/vdop/eph/epv/fps/gimbal angles in links_live); GCS merge rebuilds it. Delta status 1327 -> 891 B
(8 -> 5 chunks). Backward compatible both ways. Measured: 30/30 CONNECTED, 20/20 polls in 90 s.

## 2026-11-19 — New 5 A Pi supply checked; GCS "not answering" between polls; planner map shows the drones

**Supply.** After the switch to a "5.1 V / 5 A" supply the Pi still reports no USB-PD negotiation
(`usbpd_power_data_objects` all zero), `max_current` 0x384 = 900 mA and `usb_max_current_enable=0`: the firmware
keeps the USB ports (telemetry radio) at the 600 mA limit. EXT5V measured 4.80-4.91 V at the board. At 00:28:20 the
radio's CP2102 dropped off USB for 77 s (`device disconnected`, back as ttyUSB1 with `failed set request 0x12
status: -110`) while the Pi stayed up: every status poll failed in that window. Fix on the Pi (user, sudo):
`usb_max_current_enable=1` under `[all]` in /boot/firmware/config.txt (only with a real 5 A supply), shorter/thicker
5 V leads or a 5.2 V setting. (The 00:31 reboot was the user unplugging power, not a reset.)

**GCS (aerixis_gcs, backups `*.before_fresh15_20261119`, `*.before_rxcount_20261119`).**
- `fleet.py`: `FRESH_S = 15` (was 6 s). On the radio one lost poll already pushed the status age past 6 s, the
  snapshot said STALE and every page showed the aircraft as "not answering" (16 of 40 bench samples) although the
  3-miss tolerance kept it CONNECTED. The age stays visible; the aircraft re-checks fresh ground state itself
  before reconcile/start (engine.reconcile_ground, manager.reconcile).
- `mavlink_bridge.py`: radio RX bytes/frames are counted (Links page showed 0 KB received on serial; old bug).
- `page-plan.js` + `mapview.js` (backups `*.before_drones_20261119`): drone icons on the Plan map (they were only on
  Live); the first GPS fix centres the map on the drones once (not over a loaded area or while drawing); a
  "Show the drones" map button; a note per drone ("no GPS position yet (none · 0 sat …)"). Indoors there is no fix,
  so no icon - the drone only sends latitude/longitude (`rescue.gps`) with a valid fix.
- Tests: 61 passed (+ Freshness x2, RX counter in test_radio_reopen).

**Onboard (status_delta.py) = quick15, deployed 00:49 (image 4f279c6014ca; rollback: tag quick14 as pi5 + ./aerixis restart).** `sats`, `lock_state`, `locked`, `label`,
`suppressed` are live link values: outdoors the satellite count changes every few seconds and the lock flips while
tracking, so nearly every reply resent the whole links block (7-11 chunks instead of 6). +55 B per reply.
Manager tests 23 passed. Deploy: scratchpad quick15/deploy_quick15.sh (`switch` argument retags + restarts).

**Measured after the GCS restart (bench, onboard quick14):** 58/58 polls OK in 150 s, telemetry gaps <= 0.6 s;
an earlier 2-minute window had 12/20 with replies missing entirely (radio silent; drone answered locally in 0.4 s).
After quick15: 20 repeat polls on the Pi while the tracker went SEARCHING -> LOCKED: links block resent 0 times,
every reply 918-963 B = 6 chunks. Over the radio 16/20 OK in 2 min: one ~30 s radio silence (00:52:24-00:52:53, no USB
event, drone answering locally) - still open, next step is the USB current setting above.

## 2026-11-19 (01:20) — Mission manager dead after the Pi restarts away from Wi-Fi: the Pi clock (quick16)

**Symptom.** Drone moved away from the hotspot (Pi restarted ~01:00 on the way): MAVLink telemetry fine (0.9 Hz,
<1 s gaps), every mission-manager poll FAIL with no reply chunk at all - still failing with the drone 15 cm from the
GCS radio. Not range.

**Cause.** No time source on the Pi in the field (no RTC battery, no internet): aerixis-time.service waited 40 s,
`synchronized=no`, held the clock at the last saved time (00:32 while the real time was 01:00): **30 min behind**.
radio.py `Receiver.accept` drops every frame unless `now <= expires <= now + 301` (sender clock + 60 s TTL), so the
relay silently discarded every authentic GCS request. This is also the likely reason behind "in the hall it works,
outside mission manager error": in the hall the Pi boots with hotspot internet time.

**Fix (quick16, deployed 01:19, image 768d6daad29c; rollback quick15).** `radio.authentic_expiry()` (HMAC-checked
expiry, any clock) in radio.py and the GCS copy radio_codec.py; `RadioRelay.follow_clock()` (identical in both
radio_rpc.py copies): an authentic frame outside the window sets the relay clock to the GCS's (expires - 60);
replies are stamped with that clock. Replay guard: never to a GCS time at or before the newest one seen, kept in
`radio_clock.json` next to the pairing token (saved every >= 30 s of GCS time). Gateway passes the file and logs
"Radio clock now follows the GCS: moved +N s" (WARN, reaches the GCS log). Tests: test_radio_clock.py in both
(behind 4.5 days, ahead 10 min, recorded start replayed after a reboot does not run, forged frame ignored).
Runtime 266 + gateway 26 + GCS 65 passed (mesh/gateway tests need the user site, no PYTHONNOUSERSITE).
Measured on the drone, clock still 30 min behind: CONNECTED 16 s after restart, 30/30 CONNECTED, 18/20 polls in 90 s.

**Still open.** The rest of the onboard stack still runs on the wrong wall clock (log times, server_time 30 min off);
an RTC battery on the Pi 5 J5 connector (or GPS time from PX4) would give the Pi real time at every boot.
Also seen 01:06-01:09: 9 arm/disarm cycles through the GCS (last_command "Command 400: accepted"), each ending
"AERIXIS control stopped: No fresh controller command" -> DISARM.

## 2026-11-19 (01:40) — "Connects, disconnects, unable to upload" over the radio (quick17 + GCS)

The 01:26 upload DID stage onboard ("Mission received, checksum verified and node schema validated", VALIDATED),
but the GCS never got the reply and reported failure; retries failed. Four causes (QGC works on the same radio
because MAVLink re-requests only the one lost parameter/mission item; our link needed every chunk):
1. GCS RadioClient re-encoded a resend under a NEW transfer id: a big upload restarted from zero each try, one
   lost chunk per try = never complete. Now the SAME frames are resent (new ones only near the 60 s TTL).
2. RadioRelay only recognised a repeat once the whole re-upload had arrived; Receiver ignores a completed transfer.
   Now a frame of a completed transfer is answered from the reply cache (at most every 2 s). Both relay copies.
3. fleet.command fetched a FULL status (~11 chunks) as identity check before every command; often failed, so the
   command was never sent. Skipped on the radio (signed per-drone requests + relay drone_id check); HTTP keeps it.
4. During a command the radio stays held (unchanged on purpose: releasing it let status chunks reset the
   command's stall timer); 1-3 make uploads short.
Tests (fail on the old code, pass now): UploadTests (every 5th uplink frame lost; lost reply + every resend
losing a frame), RelayRepeats, CommandPath. Runtime 267, gateway 26, GCS 73 passed.
Deployed: Pi pi5-v1.1.7-quick17 (635bd0834953, = quick16 + radio_rpc.py; rollback quick16), GCS restarted 01:38.
After: CONNECTED again; remaining zero-chunk failures coincide with the Pi radio's USB stalling
(`cp210x ttyUSB0: failed set request 0x12 status: -110`, 01:39) - Pi USB current still capped (see 00:28 entry).

## 2026-11-19 (02:00) — GCS link moved to the SIYI IP bridge (MK15 air unit -> HM30 ground unit)

Drone: MK15 air unit + A8 mini + Pi eth0 on one switch (the MK15 air unit pairs with the user's HM30 ground unit;
video already worked). Laptop: HM30 ground unit Ethernet -> enp7s0, NetworkManager profile `siyi` =
192.168.144.30/24 (user ran nmcli). Pi reachable over it at 192.168.144.20 (host key = the known Pi; eth0 MAC
88:a2:9e:xx:xx:xx), RTT ~1.8 ms. No new code: Pi `pi_launcher.json` gcs_mode serial -> udp, gcs_host 192.168.144.30,
gcs_port 14551 (backup pi_launcher.json.before_siyi_udp_20261119 in /data/.config/as2); gateway listens on 14550.
GCS Connect -> UDP host 192.168.144.20 port 14550 listen 14551.
Measured 90 s: 354/354 CONNECTED, 20/20 polls, status refresh every 2.5 s (= poll interval), 0 corrupted bytes.
In UDP mode the 915 MHz radio is not used (one GCS link at a time; dual-link would need new code).
Back to the radio: Pi panel GCS link -> Radio (serial), or restore the backup + ./aerixis restart.
Pi time from the laptop (02:25): docker/raspberrypi5/install_time_hold_pi.sh boot helper now takes the GCS
laptop's clock from the GCS web server's Date header (http://192.168.144.30:8765/api/ports, override in
/etc/default/aerixis-time) when there is no internet time after 5 s; only forward (60 s slack); touches
/var/lib/systemd/timesync/clock so the next source-less boot starts closer. Nothing installed on the laptop, but
the GCS must run with --web-host 0.0.0.0 (server.py default is 127.0.0.1). Helper tested with stubs: internet,
GCS (set to the laptop second), GCS 1 day old (refused), neither (40 s, unchanged). Copied to the Pi ~/ (old copy
~/install_time_hold_pi.sh.before_gcs_time); the user installs it with sudo. The relay clock-follow (quick16)
stays as the safety net.

## 2026-11-19 (02:50) — GCS: link quality %, link speed, tree upload progress

- Link quality per aircraft from MAVLink sequence numbers (mavlink_bridge `_handle`: gap per component = lost
  packets; not after >5 s silence or for gaps >=128), last 10 s; 0 % when nothing for 3 s; `systems[sid]`
  link_pct/link_rx/link_lost and `state.link_quality` = weakest aircraft. Measures drone->GCS (downlink).
- RadioClient.progress(): the last upload/command over the link (not status polls): frames/bytes sent, raw tree
  size, speed, try, phase queued/sending/waiting/done/failed, reply chunks; in `traffic.fleet_progress`.
- UI (shared/ui, gui1+gui2): top bar "Link 98% · ↓0.8 ↑0.1 KB/s · 1/1 aircraft" (dot green >=80, amber >=40,
  red below); Connect card rows "Link quality" (bar, %, lost of total in 10 s, per system when several) and
  "Speed ↓ / ↑" (was "Traffic"); Upload card: determinate bar + line while sending, "validating onboard",
  result kept 30 s. Backups *.before_linkq_20261119 / *.before_progress_20261119.
- Tests: tests/test_link_quality.py (every 10th packet lost = 90 %, clean 100 %, silence 0 %, upload progress).
  GCS 77 passed. Checked in the browser on the SIYI link: 100 %, 0 lost of 86; Upload bar with a sample entry.

## 2026-11-19 (02:40) — Connect page: Field link = Radio (serial) or Ethernet (UDP)

page-connect.js (backup .before_eth_20261119): mode button "Field radio" -> "Field link"; in Field mode a second
switch Radio (serial) | Ethernet (UDP). Ethernet fields: Drone IP address (default 192.168.144.20), Drone port
(14550), GCS listen port (14551), kept in prefs (ethHost/ethPort/ethListen/fieldLink), separate from the
simulation's UDP settings; IPv4 checked before Open link. The form follows the link that is really open (first
update), help text and Connection chain ("Ethernet link (UDP)") follow the choice. Checked in the browser: opened
the SIYI link from the button (UDP 192.168.144.20:14550, 100 %, mission manager answering), switch toggles fields.
Seen 02:36:40-02:38:12: SIYI path down ~90 s (Pi up, unreachable on 192.168.144.20), GCS showed 0 % / no
heartbeat and recovered by itself (UDP needs no reconnect).
Cause (NetworkManager log): the LAPTOP Ethernet to the HM30 flapped - 13 carrier events 02:35-02:39, 40 at
02:44-02:52 (user: cable pulled by mistake); Open link during a flap cannot work, the link returns by itself.
Risk: laptop profile netplan-enp7s0 = 192.168.1.10 = the FC's address, same autoconnect priority (0) as `siyi`;
on the SIYI bridge it would clash with the FC. Fix (user, sudo): nmcli con modify siyi connection.autoconnect-priority 10.

## 2026-11-19 (03:00) — Drone camera in a laptop window over the SIYI link

aerixis_gcs/tools/camera_window.sh: GStreamer rtspsrc latency=0 drop-on-latency ! rtph264depay ! h264parse !
vah264dec (avdec_h264 fallback) ! autovideosink sync=false; A8 rtsp://192.168.144.25:8554/main.264 = H.264
High 1280x720 30 fps. Read-only (never the A8 control port UDP 37260 - the Pi tracker's gimbal channel).
Retries when the link drops; closing the window stops it. Headless test: 224 frames / 10 s, 0 dropped, ~3 % CPU.
Telemetry stayed 100 % with the stream open; Pi tracker fps A/B (29.3/10.3 without, 20.1/12.0 with) shows no
consistent effect (it swings 7-42 fps by itself). Laptop Ethernet to the HM30 dropped again 5x after 03:00
(loose plug); telemetry and video both resumed by themselves.

## 2026-11-19 (03:15) — Laptop<->HM30 Ethernet flapping = gigabit downshift; faster recovery after a drop

Kernel (r8169): "Downshift occurred from negotiated speed 1Gbps to actual speed 100Mbps, check cabling!" then
Link Up 100Mbps (downshifted) / Link Down every 5-7 s (03:08:34-03:09:27, 10 changes): the HM30 Ethernet cable
has 2 pairs (100 Mbit), the laptop keeps trying gigabit. Fix (user, sudo): siyi profile advertises only 100/full
(auto-negotiate yes, speed 100, duplex full) + autoconnect-priority 10.
GCS (backups *.before_kick_20261119): Fleet.kick() clears the 15 s back-off of ERROR/DISCONNECTED aircraft; called
by /api/connect (Open link) and by the bridge when an aircraft's packets resume after > 5 s silence
(MavlinkBridge.on_link_back). Tests: Kick, link-back hook. GCS 88 passed; after restart mission manager
CONNECTED 4 s after Open link.

## 2026-11-19 (03:45) — Telemetry down: laptop<->HM30 Ethernet failing; GCS moved to hotspot Wi-Fi meanwhile

Laptop enp7s0 drops: 3 (01:50-02:35), 26 (02:35-03:05), 60 (03:05-03:38), 18 in 4 min (03:38-03:42); now up and
down within the same second. Drone side fine: Pi eth0 0 drops since 02:00 (100 Mbit), A8 and both SIYI units
(192.168.144.11/.12) answer the Pi, only the laptop (.30) is unreachable -> laptop<->HM30 cable/plug/port.
`siyi` profile set without sudo (polkit allowed): autoconnect-priority 10, autoneg yes, 100/full - applies at the
next activation (needs the link up for a moment). Stopgap: the gateway (udpin) answers the last sender, so the
GCS now uses UDP 10.25.211.84:14550 (Pi on the same hotspot, host key + MAC verified): connected in 1 s, 10/10.
Pi rebooted 03:31 with internet time (no-internet clock test still open); 915 radio unplugged at both ends.

## 2026-11-20 — Laptop<->HM30 Ethernet flapping solved: Energy-Efficient Ethernet off

The HM30 worked on another laptop and this laptop's port worked on other devices: the pair failed. Laptop NIC =
Realtek RTL8111/8168 (r8169). Forcing 100/half without autoneg did not hold (the PHY renegotiates after each drop).
`sudo ethtool --set-eee enp7s0 eee off` (downshift tunable not supported) -> 0 drops in 60 s, Pi 192.168.144.20
at ~2 ms, GCS UDP 192.168.144.20:14550 link 100 %, mission manager CONNECTED. Lost at reboot unless the udev rule
/etc/udev/rules.d/90-enp7s0-eee-off.rules is added (user, sudo).

## 2026-11-20 (21:30) — GCS finds and follows the drone; no IP typing

Problem: the browser kept "Drone IP" = 192.168.144.30 (the laptop itself), Open link connected the GCS to itself;
after a GCS restart the field link stayed closed; a wrong target still showed "link 100 %" (the drone sends its
telemetry to the laptop anyway) while every request went nowhere (mission manager ERROR).
GCS (backups *.before_ownip / before_find / before_follow_20261120):
- connect() refuses the laptop's own addresses with "... is THIS laptop's own address; the drone is 192.168.144.20".
- last field link saved (config/last_field_link.json) and reopened at server start.
- MavlinkBridge._follow_drone: UDP field link moves to the address the drone's heartbeats come from (3 heartbeats,
  configured address silent 5 s; saved + fleet.kick). Live: wrong .99 -> moved to .20 in 2 s, mission manager in 3 s.
- /api/drones/find (onboard panels :8090 on every laptop network, labelled by the laptop connection, HM30 cable
  first) + Connect page "Find drone" list with Connect buttons; auto-connect when no heartbeat 6 s and exactly one
  wired drone. Networks card (/api/networks) names each laptop connection and marks the telemetry one.
Laptop HM30 Ethernet now via USB-C LAN (r8152) profile siyi-usb 192.168.144.30. GCS tests 93 passed.
v1.1.8 onboard build FAILED at apt (hotspot 294 B/s); Pi still on quick17 (has every fix).

## Still open — must not be represented as complete

1. **Hardware validation.** No A8 stream, gimbal SDK, servo or Pi thermal test has been run.
   Gimbal axis signs, mount offset, attitude reference (body vs world) and CameraInfo all still
   need measuring on the aircraft before `calibration_verified` may be set.
2. **No SITL or flight test.** Pause/resume, target loss, hold handover and overhead alignment
   are proven only against synthetic evidence.
3. **`path_clear` defaults to false.** The planner validates geometry, not obstacles. Until an
   operator asserts a checked corridor, coverage legs are refused. That is intentional.
4. **Laptop-local tree execution still exists** in `aerixis_gcs/backend/server.py`
   (`run_behavior_tree` / `_prepare_behavior_tree`). It contradicts the radio-only topology and
   should be removed or gated before deployment.
5. **JavaScript not syntax-checked** — `node` is not installed in this environment. All eight
   GCS JS files are unverified by a parser here.
6. **Launcher untested.** Written for the Pi; cannot be exercised without the hardware.
7. **Overhead drop remains physically risky.** A released package can strike the person below.
   Package mass, altitude envelope and release latency must be established with inert payloads.
8. **Mesh not measured.** LoRa airtime, latency, packet loss and fleet size are unvalidated; the
   bridge is a transport, not a routing mesh.
9. **Operator payload mode has no physical proof of delivery.** It is labelled as such everywhere.

## How to run what exists

```bash
# Laptop: plan a fleet from KML (no ROS needed)
cd /home/prince/aerostack2
./plan_fleet.sh sample_field_mission.kml --fleet fleet.json \
  --mission-id demo-1 --altitude-m 15 --output-dir ./bundle_out

# Onboard: build and start the rescue services
cd /home/prince/aerostack2/rescue_ws
PYTHONNOUSERSITE=1 colcon build --base-paths src
source install/setup.bash
ros2 launch as2_rescue_runtime rescue.launch.py drone_id:=drone0

# Onboard: the companion launcher (GCS link, mesh link, FC link, camera)
cd /home/prince/aerostack2/rescue_ws
./scripts/run_pi_launcher.sh
```

## Test commands

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
export PYTHONPATH=$PWD/aerixis/mission_planning/as2_rescue_planner:$PWD/aerixis/rescue_actions/as2_rescue_runtime:$PWD/aerixis/mission_manager/as2_mission_manager:$PYTHONPATH
python3 -m pytest aerixis/mission_planning/as2_rescue_planner/test aerixis/rescue_actions/as2_rescue_runtime/test aerixis/mission_manager/as2_mission_manager/test -q
```

## 2026-11-20 — Real drone: take-off fails and disarms on every mission after the first (fixed, image quick18)
- Symptom: arm OK, then "Control mode not established", "AERIXIS control stopped: No fresh controller command",
  PX4 leaves Offboard (shows as Position mode), mission FAILURE, auto-disarm.
- Cause: `ControllerHandler::platformInfoCallback` reset `control_mode_established_` on disarm/offboard loss but kept
  `control_mode_in_/out_`, so controller/info still reported POSITION. The take-off motion handler compares against that
  and skipped `set_control_mode`, so the controller never ran.
- Fix: `framework/as2_motion_controller/src/controller_handler.cpp` also resets both modes to UNSET.
- Test: `ReportedModeIsClearedWhenDisarmed` in `tests/as2_motion_controller_gtest.cpp` (fails without the fix, 6/6 pass with it).
- Pi: built in a temp container from quick17, committed as `as2-rescue-onboard:pi5-v1.1.7-quick18`, tagged `pi5`
  (quick17 kept for rollback: `docker tag as2-rescue-onboard:pi5-v1.1.7-quick17 as2-rescue-onboard:pi5 && docker compose up -d --force-recreate`).
- Still to verify: a real take-off, twice in a row without rebooting the Pi.

## 2026-11-21 — Real drone: take-off aborted AIRCRAFT_UNSTABLE on the ground, 2.8 s after arming (fixed, image quick19)
- quick18 worked (take-off now requests POSITION mode). The next stop: `ABORT AIRCRAFT_UNSTABLE: tilt=0.27 tilt_rate=55.6
  vibration=10.3` (second try: tilt 0.36, tilt_rate 23, vibration 7.7) with the drone level on the ground, motors spooling up.
  Chain: abort -> emergency stop -> Offboard dropped (POSCTL) -> land/recovery fail -> PX4 disarms.
- Cause: the stability check used ONE raw gyro sample (motor vibration noise) and the raw accelerometer spread, which is
  high on the ground at spool-up.
- Fix: `runtime_node.rate_estimate` = mean gyro over 0.3 s for tilt/body rate; `safety.py` treats TAKING_OFF slower
  than 0.3 m/s as ground contact for vibration (tilt and rates still checked). Tests: `test/test_takeoff_spool_up.py` (6).
- Runtime suite: 270 passed, 2 failed (test_avoidance_layer head-on bend + auto-coordinated pick) — they fail
  without this change too.
- Pi: quick19 = quick18 + runtime_node.py/safety.py; tagged pi5 (quick18 kept). Still to verify: a real take-off.

## 2026-11-21 (later) — Real drone: took off to ~1.5 m, aborted AIRCRAFT_UNSTABLE, then hovered in PX4 hold
- quick19 worked on the ground. In the air the abort was vibration only: `tilt=1.2-1.5 tilt_rate=2.5-3.6
  vibration=8.9-9.0` at 0.9-1.5 m climbing 0.35 m/s, i.e. a stable climb.
- Fix 1 (runtime, `safety.py`): `max_vibration_rms` 6 -> 20 (only a shaking airframe, ~2 g; loss of control shows in
  tilt/rates). Tests: test_takeoff_spool_up.py (stable climb at 9.0 does not abort; 25 does), test_core updated.
  Runtime suite 271 passed, same 2 unrelated avoidance failures.
- Why it hovered: TakeoffBehavior sends EMERGENCY on any non-success end; the pixhawk platform then revokes
  Offboard and commands PX4 LOITER, so the mission's return/land is rejected ("platform is not flying").
- Fix 2 (source only, `takeoff_behavior.cpp`): a cancelled (ABORTED) take-off sends TOOK_OFF and hovers under AERIXIS
  control; FAILURE still sends EMERGENCY. SITL (gazebo, direct ROS calls): cancel -> FLYING and LAND accepted; the sim
  drone never left the ground in that setup, so in-air hold + land is NOT yet verified. Not on the Pi.
- Found: `launch/sim.sh start` runs the onboard stack on ROS domain 0 (not 37): it can mix with a real drone on
  the same network. Only run the sim with the Pi off until fixed.

## 2026-11-21 (later) — AERIXIS stability limits relaxed to "real loss of control only" (source; not on the Pi yet)
- User: take-off then land, Offboard -> Position hold; AERIXIS limits too strict, match Aerostack2.
- Aerostack2 has no tilt/rate/vibration abort. AERIXIS keeps one only for a real failure:
  `max_tilt_deg` 30 -> 60 (PX4 FD_FAIL_R/P default), `max_body_rate_dps` 45 -> 180 (mean gyro 0.3 s),
  vibration no longer aborts (`vibration_aborts=False`; unknown vibration no longer withdraws readiness);
  runtime warns every 10 s in the air above `vibration_warn_rms` 6 ("check propellers, motors, FC mount").
- Why Offboard -> Position hold: an AERIXIS abort cancels the take-off -> TakeoffBehavior sends EMERGENCY ->
  the pixhawk platform revokes Offboard and commands PX4 LOITER. Fix 2 (cancel -> hover under AERIXIS) is in the
  source, only partly verified in SITL, not deployed.
- Tests: test_takeoff_spool_up.py 10 tests; runtime suite 275 passed, same 2 avoidance failures (one earlier run
  crashed inside a ROS test, rerun clean).

## 2026-11-21 (afternoon) — Today's flight log, take-off speed 1.0 m/s, image quick20 on the Pi
- Pi ran quick19. Flight 14:15: climb to ~1.7 m in 11 s, then `ABORT AIRCRAFT_UNSTABLE tilt=1.06 rate=4.8
  vibration=8.2` (old limit 6) -> TakeoffBehavior EMERGENCY -> AERIXIS revoked Offboard + PX4 LOITER (Position
  hold) -> ReturnToLaunch rejected ("platform is not flying") -> hovered ~95 s until landed by hand.
  Also: fc_guardian saw no PX4 vehicle_status for up to 13.3 s while hovering, and short FC data gaps after
  landing (Pi <-> FC link to check).
- User: a pilot in Position mode pushes 50 % throttle and it leaves the ground at once; the AERIXIS take-off
  creeps up and shakes on the ground. Planner (both copies, identical): `TAKEOFF_SPEED_MPS = 1.0` (was 0.5;
  Aerostack2 examples use 1.0). Test test_every_takeoff_climbs_at_one_metre_per_second; planner 92 passed,
  GCS 93 passed. Takes effect for missions planned after the GCS restarts.
- quick20 = quick19 + relaxed limits (runtime_node.py, safety.py) + take-off cancel fix (as2_behaviors_motion
  rebuilt on the Pi, 14 min). Tagged pi5 at ~15:57 while disarmed; healthy, FC connected. quick19 kept.
- Not verified yet: a real flight on quick20; the cancel -> hover -> return/land path in the air.
