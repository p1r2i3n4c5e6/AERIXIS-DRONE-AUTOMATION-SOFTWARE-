# AERIXIS onboard v1.1.5 — release notes

Built 16 November 2026 natively on the Raspberry Pi 5 (64-bit ARM). Replaces v1.1.4.

## What is new in v1.1.5

**Fixed (camera lock, found on the real A8 camera with YOLO26n on the Hailo HAT, 14 November)**

1. **A person close to the camera was dropped as "target left the frame".** Any box touching a
   border counted as leaving, so a close person (head in the picture, legs cut off at the bottom)
   stopped the gimbal after 0.3 s and was released after 1 s while NanoTrack still had them at 0.9.
   Now only a side on which the box is small can be an exit, and "left the frame" is released only
   once NanoTrack has lost the person too. A person really walking out sideways is still released.
2. **A new tracking ID for the same person dropped the lock** ("identity in doubt for 1.5 s"). The
   HAT detector's score swings around 0.5 for a moving or close person, so the ID-keeper (OC-SORT)
   gave the same person new IDs. A new track that appears alone on NanoTrack's still-confident box
   now re-attaches at once; an older ID (a neighbour) still needs three matching detections.
3. **A close person was rejected as "too wide".** A person cut off at the top and bottom of the
   picture (shoulders and arms) scored 0.67-0.70 but failed the height/width shape check, so the
   lock got no confirmation for 4 s. A box cut by the picture border no longer fails that check on
   the cut side.
4. **HailoRT: no deprecated `activate()` on the shared AI HAT device** (the HailoRT scheduler
   activates the networks itself; later HailoRT versions refuse it).

Live result on the Pi with the fixes (2 minutes, one person moving close and far): 0 lock releases
(before: 4-6 per minute), LOCKED in 83 of 84 status lines, 0 errors.

## Tests

- Tracker: 110 passed (8 new; each fails on the v1.1.4 code). Planner, runtime and mission manager:
  366 passed.
- Image check: IMAGE_CHECK_RESULT

## Known issues

- Live frame rate is 18-25 fps, not 30: the detector runs back to back and NanoTrack waits for the
  AI HAT. Planned: limit the detector rate while locked.
- The flight controller's USB on the current FC failed (garbled at every plug-in, "EMI" drops on
  several cables and computers). Not a software issue; use TELEM2 or Ethernet, or a replacement FC.

## Install and roll back

Same as v1.1.4: `./install.sh` on the Pi. v1.1.4 becomes the previous image; `./aerixis rollback`
returns to it.
