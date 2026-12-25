# What is new

Installed copies show this list on their Updates page. One part per version, newest first.
Start a line with New, Better, Fixed or Security. The first sentence is the title, the rest explains it.
Write "Tested:" (what was really tried) and, if everybody should update soon, "Important: yes".
Test versions show the part "Next" or the part of the version they lead to, plus the messages of the new commits.

## 1.5.5 (2026-12-25) Updates on Windows install again

On Windows the button Install closed the program and nothing was installed. Now the new version is installed and opens by itself.

- Fixed: On Windows the button Install on the Updates page installs the new version. The installer had closed itself together with the program.
- Fixed: The network search always shows the network of a Windows that runs in a virtual machine. Now and then it was missing.

Tested: on a real Windows, the button Install in versions 1.5.2, 1.5.3 and 1.5.4. Also on Ubuntu 22.04 and 24.04.

## 1.5.4 (2026-12-24) Faults found in a full check of the program

Every part of the ground station was read and checked for faults that show only on a bad day. These were found and repaired.

- Fixed: The program starts also when its list of drones is damaged. After a power cut at the wrong moment it did not start any more. Now it starts with what can be read, tells you so, and keeps the damaged file.
- Fixed: The mission record is complete when you close the program right after landing. Summary, map and list of people were missing.
- Fixed: Every person found is written to the disk at once. Before, the list was written when the mission ended.
- Fixed: Messages of several drones are not mixed up any more. One drone could be shown with the safety state of another.
- Fixed: An emergency command says at once when no link is open. After a change from network to radio and a pulled cable it was reported as sent.
- Fixed: Speed, height and avoidance changes need a chosen drone. With none chosen they went to every drone.
- Fixed: The mission time is right when the clock of the drone is wrong. A drone without internet can be days behind.
- Fixed: One strange message does not end the link of a second drone any more.
- Fixed: On Windows, frames between drones are passed on also after one drone was switched off.
- Better: The installation guide explains the message "Smart App Control blocked an app".

Tested: 314 automatic tests on Linux with simulated radios and drones. Not yet with a real drone.

## 1.5.3 (2026-12-24) Bug fix: name of network and camera

An HM30 on your router now shows under that router with everything behind it, and all A8 cameras play side by side.

- Fixed: An HM30 on a LAN port of the router is listed under that router, beside the MK15s. It was shown as a separate network.
- Fixed: Every part has its name and address. Click an MK15 or HM30 to see its air unit, drone computer, flight controller and camera.
- Fixed: The camera behind an MK15 shows its own address. It showed none.
- Fixed: The flight controller is no longer taken for a camera.
- Fixed: An MK15 that sleeps is yellow and says so. It was shown as missing although it was on the Wi-Fi.
- Fixed: A drone that answers at two addresses is shown once in Live detection.
- Fixed: The network search is gentle on the video. It asked 250 addresses in one burst, also over the radio of the HM30.
- Fixed: The first drone card on Operations is no longer cut off beside the video.
- Fixed: The Updates page stays complete without internet and says what is wrong. It was empty whenever the update list was out of reach.
- New: Raw feed. All A8 cameras in one split screen, straight from the cameras and not through the drone computer.
- New: The small video box on the Operations map switches between Live detection and Raw feed, and can be minimised into the left corner.
- New: An HM30 on the router is reached without any setting. This computer gets the second address it needs by itself. Windows asks once.
- Better: A camera that stops is connected again within a few seconds. The page says so when Wi-Fi keeps interrupting it.
- Better: Every MK15 keeps its number: MK15 1, MK15 2 and so on.

Tested: on Linux with a real HM30, a real MK15 and two A8 mini cameras on one router. On Windows only with a simulated drone and a simulated camera.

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
