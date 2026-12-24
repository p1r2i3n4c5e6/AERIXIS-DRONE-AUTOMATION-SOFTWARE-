# What is new

Installed copies show this list on their Updates page. One part per version, newest first.
Start a line with New, Better, Fixed or Security. The first sentence is the title, the rest explains it.
Write "Tested:" (what was really tried) and, if everybody should update soon, "Important: yes".
Test versions show the part "Next" or the part of the version they lead to, plus the messages of the new commits.

## 1.5.2 (2026-12-24) Fixes from the first trial on a real Windows

The installer, the first start, an update and the removal were tried on a real Windows computer.

- Fixed: The network scanner finds the network on virtual computers, and when Windows shares its network card with Hyper-V. It showed no network there.
- Fixed: The camera window closes together with the ground station. It went on asking the camera for video, which loaded the radio link.
- Fixed: No messages about a simulation link at the very first start.

Tested: on Linux and on a real Windows (Windows Server 2025), with a simulated drone. Not yet with a real MK15 on Windows.

## 1.5.1 (2026-12-24) New design, Networks page and updates

A new design, every MK15 and HM30 found by itself, and a Windows version that can receive drone data.

- New: Networks page. Choose your router, then an MK15, to see the drone computer, camera and flight controller behind it. Green is connected, yellow is connecting, red is missing.
- New: Hardware choice. Say once which links, camera and computer you have. The program then shows only what they can use.
- New: Accounts. Admin, pilot and observer, each with their own password.
- New: Updates page. Tells you when a version is out, what is in it, and whether it is stable. One button checks and installs it.
- New: Help desk. Checks the connection step by step and has guides for HM30, MK15, USB and telemetry radios.
- New: Search. Ctrl+K finds every page, setting and guide.
- New: Voice. Reads warnings aloud when you switch it on, also without internet.
- New: Several drone links at once. One MK15 per drone, next to the main HM30 link.
- New: Live detection picture in the corner of the Operations map.
- New: Camera window on Windows. It uses the free player VLC.
- Better: The map zooms to the drone or to this computer by itself.
- Better: Two layouts, with the menu on the left or on top. The third one is gone.
- Better: Clearer menus and colours. Colour now means something: green works, yellow waits, red needs you.
- Better: Works without internet. All fonts and icons are on this computer.
- Fixed: Windows receives data from HM30 and MK15. Earlier Windows versions never read any drone data from the network.
- Fixed: Windows lists all its networks and the devices on them.
- Fixed: USB radios on COM10 and higher connect again after they were unplugged.
- Fixed: QGroundControl can stay open on the same computer. It was shown as a connected, armed drone, which stopped the network search and updates.
- Security: Only this program's own pages can send commands. Other websites cannot, and other devices have to sign in.
- Security: Windows setup opens the firewall for this program only, on private networks only.

Tested: on Linux, with simulated networks and drones. Not yet on a real Windows computer or a real drone.
Important: yes

## 1.5.0 (2026-12-24) First copy of 1.5.1, never published

- Better: The same as 1.5.1, but without the fix for QGroundControl.

## 1.4.5 (2026-12-11) Windows firewall

- Fixed: Windows setup adds firewall rules so drone data can come in over the network.
- Fixed: The uninstaller stops the running ground station first.
