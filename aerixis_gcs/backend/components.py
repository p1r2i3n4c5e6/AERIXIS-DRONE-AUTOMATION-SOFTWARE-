"""Optional parts of AERIXIS Mission Control (2026-11-12): what is installed and what is switched on.

The installer writes ``components.json`` in the configuration folder; Settings -> Components in the
GCS switches a part on or off. A part is *active* only when it is both installed (found on this
computer) and enabled. The server refuses the API of an inactive part and the web app hides it, so
a GCS without a simulator or without the Copilot shows no trace of them.

    copilot    offline chat model (llama-server + GGUF model, ~2.5 GB)
    sim_light  light simulator: PX4 SIH + the AERIXIS onboard stack (no Gazebo, no GPU)
    sim_3d     3D simulator: Gazebo + the AERIXIS onboard stack (strong GPU)

The ground station itself is always installed.
"""
import json
import os
from pathlib import Path

GCS_DIR = Path(__file__).resolve().parents[1]   # the ground-station folder (this file: backend/)
# Writable configuration (fleet lists, saved missions, simulation settings, components.json).
# A system install keeps the program read-only in /opt/aerixis and sets AERIXIS_CONFIG_DIR to
# ~/.config/aerixis; a developer checkout keeps using its own config/ folder.
CONFIG_DIR = Path(os.environ.get('AERIXIS_CONFIG_DIR') or GCS_DIR / 'config')
COMPONENTS_FILE = CONFIG_DIR / 'components.json'

INFO = {
    'copilot': dict(label='AERIXIS Copilot (offline chat model)', size='about 2.5 GB',
                    what='Plans missions and runs the GCS from a chat, in any language. Runs on this laptop, no internet.'),
    'sim_light': dict(label='Light simulator (PX4 SIH)', size='about 1.5 GB',
                      what='Simulated drones with PX4\'s own physics and sensors: no Gazebo, no graphics card, runs on any laptop. '
                           'QGroundControl connects as to a real drone.'),
    'sim_3d': dict(label='3D simulator (Gazebo)', size='about 4 GB',
                   what='Simulated drones in a 3D world with camera images (for testing the person model). Needs a strong graphics card.'),
}
ORDER = ('copilot', 'sim_light', 'sim_3d')


def _load():
    try:
        data = json.loads(COMPONENTS_FILE.read_text())
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def enabled_map():
    """{name: bool} as chosen at install time or in Settings (missing = enabled)."""
    chosen = _load().get('components') or {}
    return {name: chosen.get(name, True) is not False for name in ORDER}


def installed_map(sim=None, planner=None):
    """{name: bool} what is really on this computer (independent of the operator's choice)."""
    out = dict.fromkeys(ORDER, False)
    try:
        if planner is None:
            import llm_planner as planner
        out['copilot'] = bool(planner.find_server()[0] and planner.find_model())
    except Exception:   # a broken chat install must not break the GCS
        out['copilot'] = False
    try:
        if sim is None:
            from sim_control import SimControl as sim
        engines = sim.engines()
        launcher = getattr(sim, 'launcher_found', None)
        onboard = launcher() if callable(launcher) else True
        out['sim_light'] = bool(engines.get('sih')) and onboard
        out['sim_3d'] = bool(engines.get('gazebo')) and onboard
    except Exception:
        pass
    return out


_cache = [0.0, None]


def status(sim=None, planner=None, max_age_s=5.0):
    """Everything the web app needs: per part installed / enabled / active, plus 'simulation'.
    What is installed is looked up at most every few seconds (the web app polls often)."""
    import time
    if _cache[1] is None or time.monotonic() - _cache[0] > max_age_s:
        _cache[:] = [time.monotonic(), installed_map(sim, planner)]
    installed, enabled = _cache[1], enabled_map()
    parts = {name: dict(INFO[name], installed=installed[name], enabled=enabled[name],
                        active=installed[name] and enabled[name]) for name in ORDER}
    data = _load()
    return dict(components=parts, simulation=parts['sim_light']['active'] or parts['sim_3d']['active'],
                version=(GCS_DIR / 'VERSION').read_text().strip() if (GCS_DIR / 'VERSION').is_file() else '',
                install=data.get('install') or {}, config_dir=str(CONFIG_DIR))


def set_enabled(name, on):
    if name not in ORDER:
        raise ValueError('Unknown component')
    data = _load()
    data.setdefault('components', {})[name] = bool(on)
    CONFIG_DIR.mkdir(parents=True, exist_ok=True)
    tmp = COMPONENTS_FILE.with_suffix('.tmp')
    tmp.write_text(json.dumps(data, indent=2) + '\n')
    tmp.replace(COMPONENTS_FILE)
    return enabled_map()


def active(name, sim=None, planner=None):
    return status(sim, planner)['components'][name]['active']


def refusal(name):
    """Error text for the API of an inactive part."""
    info = INFO[name]
    return f"{info['label']} is not installed or is switched off (Settings -> Components)."
