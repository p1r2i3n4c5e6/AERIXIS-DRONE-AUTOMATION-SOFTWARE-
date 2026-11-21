# AERIXIS onboard v1.1.6 — release notes

Built 16 November 2026 natively on the Raspberry Pi 5 (64-bit ARM). Replaces v1.1.5.

## What is new in v1.1.6

**One image for any PX4 firmware on the flight controller.** v1.1.5 only understood PX4 v1.16
messages. The new Arkin Aeromind6X runs a newer PX4 (main, 3 Feb 2026, after v1.17.0), on which local
position, battery and failsafe information did not reach AERIXIS. Now:

1. **PX4 messages updated** to the firmware on the Aeromind6X (PX4 `f31e1c4277`). The older
   versions are kept in a second package (`px4_msgs_old`), nothing was removed.
2. **PX4's message translation node runs next to the DDS agent.** When the FC uses another version of
   a message than AERIXIS (for example PX4 v1.16 `vehicle_local_position` against our
   `vehicle_local_position_v1`), it converts automatically in both directions; when they match it does
   nothing.
3. **GPS and failsafe flags are checked against the FC** (PX4 does not version these messages). At
   start AERIXIS asks PX4 for the format of each topic and uses the matching layout (newest, or PX4
   v1.16). With no match it uses a stable source instead (GPS from the FC's global position) and never
   reads data with the wrong layout. The GCS drone card's FC health includes the choice
   (`px4_formats`).
4. **Kill switch fixed.** It was sent on a topic that no PX4 version passes over DDS, so it never
   reached the FC. It is now PX4's forced-disarm command, which every PX4 version accepts.

Checked live (16 November): on the Aeromind6X over Ethernet (new firmware, no translation needed,
GPS/failsafe formats matched, 0 commands sent) and on PX4 v1.16.1 SITL (translation of local
position at 98 Hz and battery; PX4 v1.16 GPS and failsafe layouts chosen automatically).

## Tests

- Runtime 260 (6 new), gateway 25, mission manager 20, planner 92, platform control ownership 17:
  all pass.
- Image check on the Pi (image sha256:a9900b5a0132): version 1.1.6, all 15 onboard packages incl.
  px4_msgs_old and translation_node, XRCE-DDS agent, message hashes equal to the Aeromind6X, PX4 v1.16
  layouts present, YOLO26n and NanoTrack HAT models, HailoRT 4.24.0, no test files. The FC link command
  (Ethernet) was run inside the image: agent + translation node start, no errors.
- Found and fixed during the image check: the FC link started the agent without its library path when
  the translation node was added (shell `a && b && (x) &` backgrounded the setup).

## Known issues

- Live frame rate 18-25 fps (detector runs back to back), as in v1.1.5.
- To link the Aeromind6X over Ethernet the Pi needs the address 192.168.1.50 on eth0 and the FC link
  set to Ethernet (`fc_mode` udp) in the onboard panel.

## Install and roll back

Same as before: `./install.sh` on the Pi. v1.1.5 becomes the previous image; `./aerixis rollback`
returns to it.
