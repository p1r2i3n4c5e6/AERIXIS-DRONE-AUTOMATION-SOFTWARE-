# AERIXIS onboard v1.1.7 — release notes

Built 17 November 2026 natively on the Raspberry Pi 5 (64-bit ARM). Replaces v1.1.6.

## What is new in v1.1.7

**The FC message-format check no longer gives up.** v1.1.6 asks the flight controller at start-up which
layout its GPS (`vehicle_gps_position`) and failsafe flags use. When the FC did not answer within 20 s
(FC not connected yet, still booting, cable plugged in later), v1.1.6 used its fallback until the next
restart: GPS from the FC's EKF global position (no fix type / satellites) and no failsafe flags (empty
FC fault list on the GCS card, no PX4 battery-failsafe backup in the runtime).

v1.1.7 uses the fallback only while waiting, keeps asking every 5 s and switches to the real topics
as soon as the FC answers, without a restart. Applies to the Pixhawk platform (GPS), the FC health
node (GPS + failsafe flags) and the rescue runtime (failsafe flags).

Checked: unit test with a fake FC that answers only after the fallback started (switches, and a final
decision is not repeated); the platform with a fake FC coming online after 25 s: fallback at 20 s,
switch to the SensorGps topic at the next request, GPS fixes published.

**Panel: where the Pi gets flight-controller data.** The Connections page's Flight controller card has a
new "Network" section (and a Scan Ethernet button; it runs by itself when the page opens). It lists the
Pi's network interfaces with their addresses, and every flight controller seen on Ethernet with its
address, PX4 system ID, and the address it sends its DDS data to, with a check that this Pi owns that
address (and the command to add it if not). It only listens for 2.5 s and changes nothing. Found on the
Aeromind6X: FC 192.168.1.10 sends DDS to 192.168.1.50:8888.

**FC link mode "Auto (Ethernet + UART)"** is listed first and is the default for new installs (the agent
listens on Ethernet and on the serial port together). Existing Pis keep their saved mode.

Everything from v1.1.6 is unchanged (PX4 multi-firmware messages, translation node, kill-switch fix).

## Tests

- Network scan: 3 unit tests (tests/rescue/test_fc_network.py) and a live scan on the Pi with the
  Aeromind6X on the switch (FC 192.168.1.10, PX4 system 1, DDS to 192.168.1.50:8888 = this Pi).
- Runtime 261 (incl. the new late-FC test), gateway 25, mission manager 20, planner 92, platform control
  ownership 17: all pass (mesh bridge tests need the normal user Python, not PYTHONNOUSERSITE=1).
- Image check: IMAGE_CHECK_RESULT

## Known issues

- Live frame rate 18-25 fps (detector runs back to back), as before.
- To link the Aeromind6X over Ethernet the Pi needs the address 192.168.1.50 on eth0 and the FC link
  set to Ethernet (`fc_mode` udp) in the onboard panel.

## Install and roll back

`./install.sh` on the Pi. v1.1.6 becomes the previous image; `./aerixis rollback` returns to it.
