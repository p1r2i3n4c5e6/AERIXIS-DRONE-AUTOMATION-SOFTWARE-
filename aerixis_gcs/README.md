# AERIXIS Mission Control (ground station)

Where everything is, in simple words.

```
aerixis_gcs/
├── start_gcs.sh        Start the ground station for development (server + window)
├── frontend/           What you SEE
│   ├── gui1/           GUI 1: menu on the left            → http://localhost:8765/
│   ├── gui2/           GUI 2: tabs on top                  → http://localhost:8765/gui2/
│   ├── shared/         Pages, styles and icons GUI 1 and GUI 2 use (ui/js, ui/css, ui/brand, maps)
│   ├── app_window.py   Opens the GCS as a desktop application window (no browser)
│   └── README.md       History of every screen change
├── backend/            What the screens TALK TO (runs on this computer)
│   ├── server.py       Web server + the API the GUIs call
│   ├── components.py   Which optional parts are installed / switched on
│   ├── services.py     The pages below: accounts, networks, hardware, updates, help desk
│   │   ├── accounts.py, gatekeeper.py   Who may do what; other websites and devices cannot send commands
│   │   ├── netscan.py                   Router → MK15 → everything behind it, with its state
│   │   ├── hardware.py                  Your hardware → which functions the GUI shows
│   │   ├── updater.py, ed25519.py       Signed lists of new versions, download, install
│   │   ├── helpdesk.py                  Checks the connection step by step
│   │   └── lan_door.py, system_access.py   Other devices (port 8767), firewall and USB permissions
│   ├── mission_store.py, mission_archive.py   Saved missions, flight records and mission time
│   ├── llm_planner.py  AI Copilot (offline chat model)
│   ├── sim_control.py  Starts / stops the simulator
│   ├── planner_bridge.py + planner/   Mission planner (the same one the drones use)
├── as2_link/           What talks to the DRONES (AERIXIS core)
│   ├── mavlink_bridge.py   Telemetry radio / UDP link: heartbeats, telemetry, modes, arm, RTL, land
│   ├── fleet.py            Each drone's onboard mission manager (upload, start, status) over the radio
│   ├── osnet.py            Network cards, ping and ports on Windows and Linux alike
│   ├── radio_rpc.py, radio_codec.py   Small signed messages over the radio
│   └── onboard_discovery.py           Finds a drone's onboard panel on the network
├── simulation/         The 300 × 300 m rescue arena (people, trees) and its start scripts
├── installer/          Linux .deb setup wizard, Windows installer, archive installer
├── apps/               AERIXIS Link (Android app for the MK15), offered on the Help desk page
├── tools/              publish.sh (give everybody a new version), release.sh (build + keep each version), run_tests.sh
├── tests/              Automatic tests  (run: see below)
├── docs/               Old README, sample KML
├── config/             YOUR settings on this computer: drone lists (with pairing tokens!), saved missions
├── copilot_model/      The AI Copilot's chat program and model (2.5 GB, offline)
├── mission_records/    Every mission flown: Simulation/ and Real_Hardware/ Mission_N (time, logs)
├── flight_logs/        Your real flight logs and flight-controller parameter snapshots
├── dist/               Built packages (.deb, .exe, .tar.gz)
└── legacy/             Old files you chose to keep; not used
```

Run the tests:

```bash
cd ~/aerixis_gcs && bash tools/run_tests.sh
```

Give everybody who installed it a new version (details at the top of `tools/publish.sh`):

```bash
tools/publish.sh push "Fixed: the map jumped"
```

Every day: GitHub builds it, tries it on a real Windows and offers it as a **test version**. The message is what
people read on their Updates page.

```bash
tools/publish.sh stable
```

A **stable version** for everybody: raise `VERSION`, describe it in `CHANGELOG.md`, then run this.

The drone side (AERIXIS core) is in `~/aerostack2` — see its `README_FOLDERS.md`.

## Why GUI 1 and GUI 2 are not "only HTML"

`gui1/index.html` and `gui2/index.html` are only the page frames (about 100 lines each). Everything you see in them
is built by the JavaScript in `frontend/shared/ui/js/` (one file per page, plus the map, the drone cards, the
Copilot, ...) and styled by `frontend/shared/ui/css/`. GUI 1 and GUI 2 share all of it; only the layout differs.
They use plain JavaScript: no React and no build step.
