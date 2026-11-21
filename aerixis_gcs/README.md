# AERIXIS Mission Control (ground station)

Where everything is, in simple words.

```
aerixis_gcs/
├── start_gcs.sh        Start the ground station for development (server + window)
├── frontend/           What you SEE
│   ├── gui1/           GUI 1: menu on the left            → http://localhost:8765/
│   ├── gui2/           GUI 2: tabs on top                  → http://localhost:8765/gui2/
│   ├── gui3/           GUI 3: React + three.js (3D)        → http://localhost:8765/gui3/
│   │                   src/ = the code, dist/ = what is served (npm run build), node_modules/ = never shipped
│   ├── shared/         Pages, styles and icons GUI 1 and GUI 2 use (ui/js, ui/css, ui/brand, maps)
│   ├── app_window.py   Opens the GCS as a desktop application window (no browser)
│   └── README.md       History of every screen change
├── backend/            What the screens TALK TO (runs on this computer)
│   ├── server.py       Web server + the API the GUIs call
│   ├── components.py   Which optional parts are installed / switched on
│   ├── mission_store.py, mission_archive.py   Saved missions, flight records and mission time
│   ├── llm_planner.py  AI Copilot (offline chat model)
│   ├── sim_control.py  Starts / stops the simulator
│   ├── planner_bridge.py + planner/   Mission planner (the same one the drones use)
├── as2_link/           What talks to the DRONES (AERIXIS core)
│   ├── mavlink_bridge.py   Telemetry radio / UDP link: heartbeats, telemetry, modes, arm, RTL, land
│   ├── fleet.py            Each drone's onboard mission manager (upload, start, status) over the radio
│   ├── radio_rpc.py, radio_codec.py   Small signed messages over the radio
│   └── onboard_discovery.py           Finds a drone's onboard panel on the network
├── simulation/         The 300 × 300 m rescue arena (people, trees) and its start scripts
├── installer/          Linux .deb setup wizard, Windows installer, archive installer
├── tools/              release.sh (build + keep each version), build the .deb / .exe / archive, sync the planner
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
cd ~/aerixis_gcs && PYTHONPATH=backend:as2_link python3 -m pytest -q tests
```

The drone side (AERIXIS core) is in `~/aerostack2` — see its `README_FOLDERS.md`.

## Why GUI 1 and GUI 2 are not "only HTML"

`gui1/index.html` and `gui2/index.html` are only the page frames (about 100 lines each). Everything you see in them
is built by the JavaScript in `frontend/shared/ui/js/` (31 files: one per page, plus the map, the drone cards, the
Copilot, ...) and styled by `frontend/shared/ui/css/`. GUI 1 and GUI 2 share all of it; only the layout differs.
They use plain JavaScript, no React. GUI 3 (`frontend/gui3/`) is the React + three.js version, built page by page;
until it has every page, its menu links to GUI 1 for the rest.

Work on GUI 3:

```bash
cd ~/aerixis_gcs/frontend/gui3 && npm run dev      # live-reload at http://localhost:5173/gui3/ (GCS server must run)
cd ~/aerixis_gcs/frontend/gui3 && npm run build    # update what the GCS serves at /gui3/
```
