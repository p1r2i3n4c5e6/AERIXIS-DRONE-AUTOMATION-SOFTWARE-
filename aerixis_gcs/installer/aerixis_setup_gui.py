#!/usr/bin/env python3
"""AERIXIS Mission Control - setup wizard (Linux, Tk). 2026-11-12.

Opens on the first start after the .deb is installed (and from the menu: "AERIXIS Setup"). Per user,
no root needed: the program is already in /opt/aerixis; this chooses and installs the optional
parts for this user and makes the desktop icon.

  Welcome -> Licence & safety -> Components -> Install -> Finish

Components are offered only when this computer can run them (each disabled one says why):
  AI Copilot        offline chat model; an existing ~/aerixis_llm is used, otherwise downloaded (~2.5 GB)
  Light simulator   PX4 SIH: needs a PX4 1.16 SITL build and the AERIXIS onboard software (found or chosen)
  3D simulator      Gazebo: the same plus Gazebo Harmonic installed
Writes ~/.config/aerixis/aerixis.env (paths) and components.json (what is on), read by aerixis-gcs.
"""
import json
import os
import shutil
import subprocess
import sys
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

PREFIX = Path(os.environ.get('AERIXIS_PREFIX', Path(__file__).resolve().parents[1]))   # /opt/aerixis (this file: /opt/aerixis/installer/)
GCS = PREFIX / 'gcs'
CONF = Path(os.environ.get('XDG_CONFIG_HOME', Path.home() / '.config')) / 'aerixis'
VERSION = (GCS / 'VERSION').read_text().strip() if (GCS / 'VERSION').is_file() else ''
ACCENT, INK, MUTED, LINE, PAPER, OK_C, BAD_C = '#2f5bd3', '#14203a', '#5b6578', '#d8dde6', '#f5f7fb', '#1f8a5b', '#b4472f'
# Where installer/linux/build_simulator.sh builds the simulator stack (2026-11-21).
SIM_HOME = Path(os.environ.get('AERIXIS_SIM_HOME', Path.home() / 'aerixis_sim'))
BUILD_SIM = PREFIX / 'installer' / 'build_simulator.sh'
STEPS = ['Welcome', 'Licence & safety', 'Components', 'Install', 'Finish']
LICENCE = ("AERIXIS Mission Control is ground-station software for AERIXIS rescue drones.\n\n"
           "It is not certified for flight. You are responsible for every flight: follow the drone rules of your "
           "country, keep people clear, test with the propellers removed first, and keep a pilot with a radio "
           "transmitter ready to take control.\n\n"
           "Parts of this software come from open-source projects (AeroStack2, PX4, pymavlink, llama.cpp, Qwen3, "
           "Leaflet) under their own licences; their notices are installed in /opt/aerixis/licences.\n\n"
           "THE SOFTWARE IS PROVIDED \"AS IS\", WITHOUT WARRANTY OF ANY KIND.")


# ---------------- what this computer can run ----------------
def short(path):
    """~/... for paths in the home folder (readable on one line)."""
    text, home = str(path), str(Path.home())
    return '~' + text[len(home):] if text.startswith(home) else text


def find_px4(hint=''):
    for d in [hint, os.environ.get('PX4_AUTOPILOT_DIR', ''), SIM_HOME / 'PX4-Autopilot-1.16', Path.home() / 'px4_sitl/PX4-Autopilot-1.16',
              Path.home() / 'PX4-Autopilot', Path.home() / 'px4_sitl/PX4-Autopilot']:
        if d and (Path(d) / 'build/px4_sitl_default/bin/px4').is_file():
            return Path(d)
    return None


def find_core(hint=''):
    for d in [hint, os.environ.get('AERIXIS_AS2_DIR', ''), SIM_HOME / 'aerixis/aerixis_core', Path.home() / 'aerostack2', Path.home() / 'aerixis_core']:
        if d and (Path(d) / 'launch/sim.sh').is_file() and (Path(d) / 'rescue_ws/install/setup.bash').is_file():
            return Path(d)
    return None


def find_llm():
    d = next((p for p in (Path.home() / 'aerixis_gcs/copilot_model', Path.home() / 'aerixis_llm') if (p / 'runtime').is_dir()), Path.home() / 'aerixis_llm')
    return d if (d / 'runtime').is_dir() and list(d.glob('models/*.gguf')) else None


def check(px4_hint='', core_hint=''):
    px4, core, llm = find_px4(px4_hint), find_core(core_hint), find_llm()
    sih = bool(px4 and (px4 / 'build/px4_sitl_default/etc/init.d-posix/airframes/10040_sihsim_quadx').is_file())
    gz = shutil.which('gz') is not None
    # The simulated drones' MAVLink gateway needs the full pymavlink (not the GCS's bundled subset).
    env = {k: v for k, v in os.environ.items() if k != 'PYTHONPATH'}
    mav = subprocess.run([sys.executable, '-c', 'from pymavlink import mavutil'], env=env, capture_output=True).returncode == 0
    free_gb = shutil.disk_usage(Path.home()).free / 1e9
    why_sim = ('Needs the AERIXIS onboard software (built) and a PX4 1.16 SITL build on this computer: not found. '
               'Choose their folders below if they are elsewhere.' if not (core and px4) else
               'The simulated drones need pymavlink: run  python3 -m pip install --user pymavlink  and open AERIXIS Setup again.'
               if not mav else '')
    return dict(
        px4=px4, core=core, llm=llm, free_gb=free_gb,
        copilot=dict(ok=bool(llm) or free_gb > 4, why='' if llm or free_gb > 4 else 'Needs 4 GB of free disk space.',
                     note='Found on this computer in %s - no download.' % short(llm) if llm else 'Download: about 2.5 GB.'),
        sim_light=dict(ok=bool(core and sih and mav), why=why_sim or ('' if sih else 'This PX4 build has no SIH airframe (10040).'),
                       note='Found: PX4 SITL in %s, AERIXIS onboard in %s.' % (short(px4), short(core)) if core and sih else ''),
        sim_3d=dict(ok=bool(core and px4 and gz and mav), why=why_sim or ('' if gz else 'Gazebo is not installed (sudo apt install gz-harmonic).'),
                    note='Gazebo found. Needs a strong graphics card.' if core and px4 and gz else ''))


# ---------------- the wizard ----------------
class Wizard(tk.Tk):
    def __init__(self, first_run=False):
        super().__init__()
        self.first_run, self.step, self.done_ok, self.launch_after = first_run, 0, False, tk.BooleanVar(value=True)
        self.title('AERIXIS Mission Control %s - Setup' % VERSION)
        self.geometry('900x660'); self.minsize(860, 620); self.configure(bg=PAPER)
        try:
            self.icon = tk.PhotoImage(file=str(GCS / 'frontend/shared/ui/brand/aerixis-icon-192.png'))
            self.iconphoto(True, self.icon)
            self.logo = self.icon.subsample(3, 3)
        except tk.TclError:
            self.logo = None
        self.style()
        self.state_ = check()
        prev = self.previous()
        # Default: everything this computer can run, except the heavy 3D simulator.
        self.want = {k: tk.BooleanVar(value=prev.get(k, k != 'sim_3d') and self.state_[k]['ok']) for k in ('copilot', 'sim_light', 'sim_3d')}
        self.desktop = tk.BooleanVar(value=True)
        self.autostart = tk.BooleanVar(value=False)
        self.accept = tk.BooleanVar(value=False)
        self.px4_dir = tk.StringVar(value=str(self.state_['px4'] or ''))
        self.core_dir = tk.StringVar(value=str(self.state_['core'] or ''))
        self.layout()
        self.show(0)

    def previous(self):
        try:
            return json.loads((CONF / 'components.json').read_text()).get('components', {})
        except (OSError, ValueError):
            return {}

    def style(self):
        s = ttk.Style(self)
        s.theme_use('clam')
        s.configure('.', font=('Ubuntu', 10), background=PAPER, foreground=INK)
        s.configure('TFrame', background=PAPER)
        s.configure('Card.TFrame', background='white', relief='solid', borderwidth=1)
        s.configure('TLabel', background=PAPER, foreground=INK)
        s.configure('Card.TLabel', background='white')
        s.configure('Muted.TLabel', foreground=MUTED, background=PAPER)
        s.configure('CardMuted.TLabel', foreground=MUTED, background='white', font=('Ubuntu', 9))
        s.configure('Bad.TLabel', foreground=BAD_C, background='white', font=('Ubuntu', 9))
        s.configure('H1.TLabel', font=('Ubuntu', 17, 'bold'), background=PAPER)
        s.configure('TCheckbutton', background=PAPER)
        s.configure('Card.TCheckbutton', background='white', font=('Ubuntu', 10, 'bold'))
        s.map('Card.TCheckbutton', background=[('active', 'white')])
        s.configure('Accent.TButton', background=ACCENT, foreground='white', borderwidth=0, padding=(18, 7))
        s.map('Accent.TButton', background=[('disabled', '#9aaad6'), ('active', '#2549ad')])
        s.configure('TButton', padding=(14, 6))
        s.configure('Horizontal.TProgressbar', background=ACCENT, troughcolor='#e3e8f2', bordercolor=LINE, thickness=14)

    def layout(self):
        banner = tk.Frame(self, bg=ACCENT, height=74); banner.pack(fill='x'); banner.pack_propagate(False)
        if self.logo:
            tk.Label(banner, image=self.logo, bg=ACCENT).pack(side='left', padx=(20, 12))
        tk.Label(banner, text='AERIXIS Mission Control', fg='white', bg=ACCENT, font=('Ubuntu', 16, 'bold')).pack(side='left')
        tk.Label(banner, text='Setup  ·  version %s' % VERSION, fg='#dfe6fb', bg=ACCENT, font=('Ubuntu', 10)).pack(side='left', padx=12, pady=(6, 0))
        foot = tk.Frame(self, bg=PAPER, highlightbackground=LINE, highlightthickness=1); foot.pack(fill='x', side='bottom')
        self.cancel_btn = ttk.Button(foot, text='Cancel', command=self.cancel); self.cancel_btn.pack(side='right', padx=(6, 18), pady=12)
        self.next_btn = ttk.Button(foot, text='Next >', style='Accent.TButton', command=self.next); self.next_btn.pack(side='right', pady=12)
        self.back_btn = ttk.Button(foot, text='< Back', command=self.back); self.back_btn.pack(side='right', padx=6, pady=12)
        body = tk.Frame(self, bg=PAPER); body.pack(fill='both', expand=True)
        side = tk.Frame(body, bg='#e9edf5', width=190); side.pack(side='left', fill='y'); side.pack_propagate(False)
        self.step_labels = []
        for i, name in enumerate(STEPS):
            lab = tk.Label(side, text='  %d   %s' % (i + 1, name), anchor='w', bg='#e9edf5', fg=MUTED, font=('Ubuntu', 10), padx=10, pady=9)
            lab.pack(fill='x', pady=(14 if i == 0 else 0, 0))
            self.step_labels.append(lab)
        self.page = ttk.Frame(body, padding=(26, 18, 26, 8)); self.page.pack(side='left', fill='both', expand=True)

    def clear(self):
        for w in self.page.winfo_children():
            w.destroy()

    def show(self, i):
        self.step = i
        for j, lab in enumerate(self.step_labels):
            lab.configure(bg='white' if j == i else '#e9edf5', fg=ACCENT if j == i else (INK if j < i else MUTED),
                          font=('Ubuntu', 10, 'bold' if j == i else 'normal'))
        self.clear()
        [self.p_welcome, self.p_licence, self.p_components, self.p_install, self.p_finish][i]()
        self.back_btn.state(['disabled'] if i in (0, 3, 4) else ['!disabled'])
        self.next_btn.configure(text={2: 'Install', 4: 'Finish'}.get(i, 'Next >'))
        if i == 1:
            self.next_btn.state(['!disabled'] if self.accept.get() else ['disabled'])
        elif i != 3:
            self.next_btn.state(['!disabled'])
        self.cancel_btn.state(['disabled'] if i == 4 else ['!disabled'])

    # ----- pages -----
    def p_welcome(self):
        ttk.Label(self.page, text='Welcome', style='H1.TLabel').pack(anchor='w')
        ttk.Label(self.page, wraplength=600, justify='left', text=(
            'This sets up AERIXIS Mission Control for you: the ground station that plans rescue missions, '
            'uploads them to the drones and follows them live.\n\n'
            'Next you choose the optional parts: the AI Copilot and the simulators. Without a drone you can '
            'fly missions in the simulator, and QGroundControl connects to the simulated drones like to '
            'real ones.\n\nThe ground station program itself is already installed.')).pack(anchor='w', pady=(10, 0))

    def p_licence(self):
        ttk.Label(self.page, text='Licence and safety', style='H1.TLabel').pack(anchor='w')
        box = tk.Text(self.page, height=14, wrap='word', relief='solid', bd=1, font=('Ubuntu', 10), padx=10, pady=8)
        box.insert('1.0', LICENCE); box.configure(state='disabled'); box.pack(fill='both', expand=True, pady=10)
        ttk.Checkbutton(self.page, text='I have read this and I accept it', variable=self.accept,
                        command=lambda: self.next_btn.state(['!disabled'] if self.accept.get() else ['disabled'])).pack(anchor='w')

    def p_components(self):
        ttk.Label(self.page, text='Choose components', style='H1.TLabel').pack(anchor='w')
        ttk.Label(self.page, style='Muted.TLabel', wraplength=600, justify='left',
                  text='Parts this computer cannot run are greyed out with the reason. Change it later with AERIXIS Setup in the menu.').pack(anchor='w', pady=(2, 8))
        st = self.state_
        rows = [('gcs', 'Ground station', 'Missions, maps, drone status, diagnosis. Always installed.', None),
                ('copilot', 'AI Copilot - offline chat model', 'Plans missions and runs the GCS from a chat, in any language. ' + st['copilot']['note'], st['copilot']),
                ('sim_light', 'Light simulator - PX4 SIH', 'Simulated drones on any laptop: no Gazebo, no graphics card. QGroundControl connects. ' + st['sim_light']['note'], st['sim_light']),
                ('sim_3d', '3D simulator - Gazebo', '3D world and camera images for testing the person model. ' + st['sim_3d']['note'], st['sim_3d'])]
        for key, title, text, info in rows:
            card = ttk.Frame(self.page, style='Card.TFrame', padding=(12, 8)); card.pack(fill='x', pady=3)
            var = self.want.get(key) or tk.BooleanVar(value=True)
            cb = ttk.Checkbutton(card, text=title, variable=var, style='Card.TCheckbutton')
            cb.pack(anchor='w')
            if key == 'gcs' or (info and not info['ok']):
                cb.state(['disabled'])
            ttk.Label(card, text=text, style='CardMuted.TLabel', wraplength=600, justify='left').pack(anchor='w', padx=(22, 0))
            if info and not info['ok']:
                ttk.Label(card, text='Not available: ' + info['why'], style='Bad.TLabel', wraplength=560, justify='left').pack(anchor='w', padx=(22, 0))
        if not (st['sim_light']['ok'] and st['sim_3d']['ok']):
            pick = ttk.Frame(self.page); pick.pack(fill='x', pady=(6, 0))
            ttk.Button(pick, text='Choose AERIXIS onboard folder...', command=lambda: self.browse(self.core_dir)).pack(side='left')
            ttk.Button(pick, text='Choose PX4 folder...', command=lambda: self.browse(self.px4_dir)).pack(side='left', padx=6)
            if BUILD_SIM.is_file():
                ttk.Button(pick, text='Download and build the simulator (1-2 h, 15 GB)...',
                           command=self.build_simulator).pack(side='left')
        opts = ttk.Frame(self.page); opts.pack(fill='x', pady=(10, 0))
        ttk.Checkbutton(opts, text='Desktop icon', variable=self.desktop).pack(side='left')
        ttk.Checkbutton(opts, text='Start the ground station when I log in', variable=self.autostart).pack(side='left', padx=16)
        ttk.Label(opts, style='Muted.TLabel', text='Free disk space: %.0f GB' % st['free_gb']).pack(side='right')

    def build_simulator(self):
        """Run build_simulator.sh in a terminal window (it asks for the sudo password and, for the private
        AERIXIS repository, the GitHub login). Open AERIXIS Setup again when it says 'Simulator stack ready'."""
        cmd = 'bash %s; echo; read -p "Press Enter to close this window" _' % BUILD_SIM
        for term in (['gnome-terminal', '--', 'bash', '-c', cmd], ['x-terminal-emulator', '-e', 'bash', '-c', cmd],
                     ['konsole', '-e', 'bash', '-c', cmd], ['xterm', '-e', 'bash', '-c', cmd]):
            if shutil.which(term[0]):
                subprocess.Popen(term, start_new_session=True)
                return
        messagebox.showinfo('AERIXIS Setup', 'No terminal found. Run this in a terminal:\n\nbash %s' % BUILD_SIM)

    def browse(self, var):
        d = filedialog.askdirectory(title='Choose a folder', initialdir=var.get() or str(Path.home()))
        if d:
            var.set(d)
            self.state_ = check(self.px4_dir.get(), self.core_dir.get())
            for k in self.want:
                self.want[k].set(self.want[k].get() and self.state_[k]['ok'])
            self.show(2)

    def p_install(self):
        ttk.Label(self.page, text='Installing', style='H1.TLabel').pack(anchor='w')
        self.status = ttk.Label(self.page, text='Preparing...'); self.status.pack(anchor='w', pady=(10, 4))
        self.bar = ttk.Progressbar(self.page, mode='determinate', maximum=100); self.bar.pack(fill='x')
        self.log = tk.Text(self.page, height=13, relief='solid', bd=1, font=('Ubuntu Mono', 9), bg='white', padx=8, pady=6)
        self.log.pack(fill='both', expand=True, pady=10)
        self.next_btn.state(['disabled'])
        threading.Thread(target=self.install, daemon=True).start()

    def p_finish(self):
        ok = self.done_ok
        ttk.Label(self.page, text='Setup complete' if ok else 'Setup stopped', style='H1.TLabel').pack(anchor='w')
        chosen = [t for k, t in (('copilot', 'AI Copilot'), ('sim_light', 'Light simulator (PX4 SIH)'), ('sim_3d', '3D simulator (Gazebo)')) if self.want[k].get()]
        ttk.Label(self.page, wraplength=600, justify='left', text=(
            ('AERIXIS Mission Control is ready.\n\nInstalled for you: ground station%s.\n\n' % (''.join(', ' + c for c in chosen)))
            + ('Start it from the desktop icon or the application menu. ' if ok else 'See the messages on the previous page. ')
            + 'Change the parts later with "AERIXIS Setup" in the menu.'
            + ('\n\nSimulation: Connect page -> Simulation (SITL) -> Simulator: Light or 3D -> Start simulation. '
               'QGroundControl on this computer connects to the simulated drones by itself (UDP 14550).' if self.want['sim_light'].get() or self.want['sim_3d'].get() else ''))).pack(anchor='w', pady=(10, 14))
        if ok:
            ttk.Checkbutton(self.page, text='Start AERIXIS Mission Control now', variable=self.launch_after).pack(anchor='w')

    # ----- work -----
    def ui(self, fn, *args):
        self.after(0, lambda: fn(*args))

    def write(self, text):
        self.ui(lambda: (self.log.insert('end', text + '\n'), self.log.see('end')))

    def progress(self, pct, text):
        self.ui(lambda: (self.bar.configure(value=pct), self.status.configure(text=text)))

    def install(self):
        try:
            CONF.mkdir(parents=True, exist_ok=True)
            env = {}
            st = self.state_
            self.progress(3, 'Saving settings')
            if self.want['copilot'].get():
                if st['llm']:
                    env['AERIXIS_LLM_DIR'] = str(st['llm'])
                    self.write('AI Copilot: using %s (no download)' % short(st['llm']))
                else:
                    dest = Path.home() / '.local/share/aerixis/llm'
                    env['AERIXIS_LLM_DIR'] = str(dest)
                    self.write('AI Copilot: downloading to %s' % dest)
                    proc = subprocess.Popen([sys.executable, str(PREFIX / 'installer/fetch_copilot.py'), '--dest', str(dest)],
                                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
                    last = ''
                    for line in proc.stdout:
                        line = line.strip()
                        if line.startswith('PROGRESS '):
                            pct, text = line[9:].split(' ', 1)
                            self.progress(5 + int(pct) * 0.85, 'AI Copilot: ' + text)
                            if text.split(':')[0] != last:
                                last = text.split(':')[0]; self.write('  ' + text)
                        elif line:
                            self.write('  ' + line)
                    if proc.wait() != 0:
                        raise RuntimeError('The AI Copilot could not be installed (see above). Everything else is installed; run AERIXIS Setup again later.')
            if self.want['sim_light'].get() or self.want['sim_3d'].get():
                env.update(AERIXIS_AS2_DIR=str(st['core']), PX4_AUTOPILOT_DIR=str(st['px4']), PX4_SITL_DIR=str(st['px4'].parent),
                           AERIXIS_ARENA_SIM=str(GCS / 'simulation/aerixis_sim'))
                self.write('Simulator: AERIXIS onboard software %s, PX4 %s' % (short(st['core']), short(st['px4'])))
            self.progress(92, 'Writing your settings')
            (CONF / 'aerixis.env').write_text(''.join('export %s=%s\n' % (k, json.dumps(v)) for k, v in sorted(env.items())))
            data = {}
            try:
                data = json.loads((CONF / 'components.json').read_text())
            except (OSError, ValueError):
                pass
            data['components'] = {k: bool(v.get()) for k, v in self.want.items()}
            data['install'] = dict(prefix=str(PREFIX), version=VERSION, updated=time.strftime('%Y-%m-%d %H:%M'), by='setup wizard')
            (CONF / 'components.json').write_text(json.dumps(data, indent=2) + '\n')
            self.write('Settings: %s' % short(CONF))
            self.shortcuts()
            self.progress(100, 'Done')
            self.done_ok = True
            self.ui(lambda: (self.next_btn.state(['!disabled']), self.next_btn.configure(text='Next >')))
        except Exception as exc:   # show it, never leave the window hanging
            self.write('ERROR: %s' % exc)
            self.progress(100, 'Stopped')
            self.ui(lambda: self.next_btn.state(['!disabled']))

    DESKTOP_ENTRY = ('[Desktop Entry]\nType=Application\nName=AERIXIS Mission Control\n'
                     'Comment=Plan, upload and fly AERIXIS rescue missions; simulate without a drone\n'
                     'Exec=/usr/bin/aerixis-gcs\nIcon=aerixis\nTerminal=false\nCategories=Science;Engineering;\nStartupNotify=true\n'
                     'StartupWMClass=aerixis-gcs\n')

    def shortcuts(self):
        entry = Path('/usr/share/applications/aerixis-gcs.desktop')
        if not entry.is_file():           # not installed system-wide (e.g. unpacked for a test): same content
            entry = CONF / 'aerixis-gcs.desktop'
            entry.write_text(self.DESKTOP_ENTRY)
        if self.desktop.get():
            desk = Path(subprocess.run(['xdg-user-dir', 'DESKTOP'], capture_output=True, text=True).stdout.strip() or Path.home() / 'Desktop')
            desk.mkdir(parents=True, exist_ok=True)
            icon = desk / 'aerixis-gcs.desktop'
            shutil.copy(entry, icon); icon.chmod(0o755)
            subprocess.run(['gio', 'set', str(icon), 'metadata::trusted', 'true'], capture_output=True)
            self.write('Desktop icon: %s' % short(icon))
        auto = Path.home() / '.config/autostart/aerixis-gcs.desktop'
        if self.autostart.get():
            auto.parent.mkdir(parents=True, exist_ok=True); shutil.copy(entry, auto)
            self.write('Starts at login: %s' % auto)
        elif auto.exists() and not self.autostart.get():
            auto.unlink()

    # ----- buttons -----
    def next(self):
        if self.step == 4:
            if self.done_ok and self.launch_after.get():
                subprocess.Popen(['/usr/bin/aerixis-gcs', '--after-setup'], start_new_session=True)
            self.destroy(); return
        self.show(self.step + 1)

    def back(self):
        self.show(max(0, self.step - 1))

    def cancel(self):
        self.destroy()


if __name__ == '__main__':
    w = Wizard(first_run='--first-run' in sys.argv)
    w.mainloop()
    sys.exit(0 if w.done_ok else 1)
