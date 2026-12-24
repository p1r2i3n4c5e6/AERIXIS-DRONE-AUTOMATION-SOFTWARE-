# Installing AERIXIS Mission Control

AERIXIS Mission Control is the ground station of the AERIXIS rescue-drone software. You use it to
plan missions, upload them to the drones and follow them. It works without internet.

## Linux: the .deb package (recommended)

Double-click `aerixis-gcs_<version>_all.deb` to open it in the App Center and press Install, or run:

```bash
sudo apt install ./aerixis-gcs_<version>_all.deb
```

Then open **AERIXIS Mission Control** from the application menu or the desktop icon. It opens as its own
application window (no web browser). Closing the window quits it. The first time it starts, the
**AERIXIS Setup** wizard opens. In it you:

- accept the licence and safety notes;
- choose the optional parts: **AI Copilot**, **Light simulator (PX4 SIH)** and **3D simulator
  (Gazebo)**;
- choose a desktop icon and whether to start at login.

Parts this computer can't run are greyed out, with the reason. For example, the simulators need
the AERIXIS onboard software and a PX4 1.16 build. Run **AERIXIS Setup** from the menu to change your
choices later.

**Simulator not on this computer yet?** Press **Download and build the simulator** on the Components
page (Ubuntu 22.04 only). A terminal opens and builds everything from source: ROS 2 Humble, the
AERIXIS core from the AERIXIS GitHub repository (asks for your GitHub login while it is private),
the Micro XRCE-DDS agent and PX4 v1.16.1 with the AERIXIS patch. It takes 1–2 hours and about
15 GB in `~/aerixis_sim`. When it says *Simulator stack ready*, open AERIXIS Setup again and tick
the simulator. From a terminal: `bash /opt/aerixis/installer/build_simulator.sh` (add `--3d` for
Gazebo).

**Without a drone:** on the Connect page choose **Simulation (SITL)**, then **Simulator: Light**,
then **Start simulation**. QGroundControl on the same computer connects to the simulated drones by
itself (UDP 14550).

## Windows 10 / 11: the .exe installer

Run `AERIXIS-Mission-Control-Setup-<version>.exe`. The setup wizard asks for:

- the licence;
- the components: ground station, desktop icon, AI Copilot (downloaded during installation);
- the install folder.

Then it finishes with **Start AERIXIS Mission Control now**. The app opens in its own window, which
uses Microsoft Edge WebView2 (built into Windows 10 and 11).

The installer is not code-signed yet. Windows SmartScreen may say "Windows protected your PC":
click **More info**, then **Run anyway**. The simulators are shown but greyed out:
they need Linux. Uninstall from **Settings → Apps**. Your settings stay in `%APPDATA%\AERIXIS`.

**"Smart App Control blocked an app that may be unsafe".** Some Windows 11 computers show this, and there is no
**Run anyway**: this protection starts only programs whose publisher Windows knows. Nothing is broken, and nothing in
the installer can change it before it is signed. Until then use another computer or the Linux version. The owner of
the computer can switch Smart App Control off (Windows Security → App & browser control), but that takes the
protection away for every program on it.

**Windows Firewall stays on.** The installer adds rules for this program only: it may receive data from
private networks (the HM30 cable, your router, an MK15 hotspot), and nothing from the internet. If a drone
still shows "no heartbeat", open **Help desk** in the program: it checks the firewall, the cable, the
Wi-Fi and the drone one after the other, and has an **Allow it** button.

**Raw feed** (every camera in one window) and the camera window: they need VLC on Windows. Install it from
videolan.org. *Live detection* works without it.

## Updates

The program looks for a new version every few hours and shows a badge on **Updates** when there is one.
The page lists what is new and whether the version is stable. Press **Install**: the program closes,
installs the update and opens again. It never installs by itself, and never while a drone is armed.

- **Stable**: tested releases, for flying. This is the default.
- **Test**: every new version at once, for trying out on the bench.

Every version is signed. A changed or damaged installer is deleted, not installed.

## Linux: the archive (any distribution)

```bash
tar -xzf aerixis-gcs-<version>-linux.tar.gz
cd aerixis-gcs-<version>-linux
./install.sh install
```

The installer asks which optional parts you want. You can add or remove any of them later.

| Part | Size | What it gives you |
|---|---|---|
| Ground station | small | Always installed: missions, maps, drone status, diagnosis |
| AERIXIS Copilot | about 2.5 GB | Chat that plans missions and runs the GCS, in any language, offline |
| Light simulator (PX4 SIH) | about 1.5 GB | Simulated drones on any laptop: no Gazebo, no graphics card; QGroundControl connects as to a real drone |
| 3D simulator (Gazebo) | about 4 GB | Simulated drones in a 3D world with camera images; needs a strong graphics card |

Other ways to install:

- `./install.sh install --user` installs only for you, without sudo, into `~/.local/share/aerixis-app`.
- `./install.sh install --components copilot,sim_light --yes` installs with no questions.
- `aerixis-setup add sim_light --build` downloads and builds the simulator first (Ubuntu 22.04, 1–2 hours).
- `--service` starts the ground station automatically when you log in.

After installing, open **AERIXIS Mission Control** from the application menu, or run
`aerixis-gcs`.

## Change what is installed

```bash
aerixis-setup status
aerixis-setup add copilot
aerixis-setup remove sim_3d
aerixis-setup uninstall            # settings and missions are kept
aerixis-setup uninstall --purge    # also deletes the settings
```

You can also switch an installed part on or off inside the ground station: open the palette button
and choose **Software → Components**. A part that is switched off disappears from the screens.

## Where your data is

- **Settings:** `~/.config/aerixis` (drone list, saved missions, components).
- **Mission records:** `~/AERIXIS_Missions`.

Both are kept when you uninstall or update.

## Safety

This software is not certified for flight. Test with propellers removed, and follow your local
drone rules.
