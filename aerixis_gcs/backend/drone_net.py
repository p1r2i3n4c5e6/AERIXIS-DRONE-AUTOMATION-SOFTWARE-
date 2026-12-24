"""The way to a drone whose HM30 is plugged into a router (2026-12-24).

An HM30 on a router's LAN port puts the whole drone on that router's network, but the drone keeps its own addresses,
192.168.144.x. A computer on the same router has an address of the router's range only, so camera, air unit and drone computer
are right there and still out of reach. One more address in their range on this computer's adapter is all that is missing.

This file notices the drone (it asks the adapter who owns the drone's fixed addresses; that needs neither an address nor any
rights) and then adds 192.168.144.30, the address under which the drones know their ground station:

  * only on a router where a drone really answers, and on one adapter only;
  * not when 192.168.144.x is already reached another way: the HM30 cable, or a route through an MK15;
  * .30 is never taken from another ground station on that router: the second one gets .31, and so on;
  * nothing new is added while a drone is armed, but what was there is put back when the Wi-Fi reconnects in flight;
  * it is taken away again when the HM30 cable is plugged in, when the operator says so and when the program closes.

The first address, the router and the internet stay as they are. Windows needs an administrator for it: there the Networks page
shows a button instead (system_access.py).
"""
import ipaddress
import json
import os
import threading
import time
from pathlib import Path

import osnet
from accounts import private_write

OWN = tuple(f'192.168.144.{n}' for n in range(30, 40))
# Air unit, HM30, the drone computers and the cameras (docs/FOUR_DRONE_LINKS.md).
DRONE = tuple(f'192.168.144.{n}' for n in (11, 12, 20, 21, 22, 23, 25, 26, 27, 28))
ASK_S = 8.0
TAKEN = 'Every ground station address (192.168.144.30 to .39) is in use on this network.'


def allowed():
    """The tests and trial copies must not touch this computer's network settings."""
    return os.environ.get('AERIXIS_NETWORK_CHANGES', '1') != '0'


class DroneNet:
    def __init__(self, config_dir, system=osnet, clock=time.monotonic):
        self.path, self.system, self.clock = Path(config_dir) / 'drone_net.json', system, clock
        self.lock = threading.RLock()
        self.mine = None                    # {device, address, router}: added by this program
        self.off = []                       # routers (their network card) where the operator does not want it
        self.offer = None                   # {device, router}: a drone answers there, but the address could not be added
        self.declined = None                # {device, router}: on this router the operator does not want it
        self.error = ''
        self.asked = {}                     # device -> when it was asked last
        try:
            saved = json.loads(self.path.read_text(encoding='utf-8'))
            mine = saved.get('mine')
            self.off = [str(m) for m in saved.get('off') or []][:50]
            if isinstance(mine, dict) and mine.get('address') in OWN and mine.get('device'):
                self.mine = {k: str(mine.get(k) or '') for k in ('device', 'address', 'router')}
        except (OSError, ValueError, AttributeError, TypeError):
            pass

    def _save(self):
        try:
            private_write(self.path, json.dumps(dict(mine=self.mine, off=self.off), indent=1))
        except OSError:
            pass                            # a full disk must not stop the search

    def state(self):
        with self.lock:
            return dict(mine=dict(self.mine) if self.mine else None, offer=dict(self.offer) if self.offer else None, error=self.error,
                        declined=dict(self.declined) if self.declined else None)

    # ------------------------------------------------------------------------------------------- deciding
    def tend(self, nets, routes=(), armed=False):
        """One look, called by the network scan. nets: [{device, own_ip, kind, gateway, router (its network card), known (a drone was
        seen on it, or the page is open), mk15 (network cards of the MK15s on it), hint (a drone computer there says it has a
        192.168.144.x address)}]. True when an address came or went."""
        with self.lock:
            self.declined = next((dict(device=n['device'], router=n['router']) for n in nets if n['kind'] == 'router' and n['router'] in self.off), None)
            drone = [n for n in nets if n['kind'] == 'siyi']
            mine = next((n for n in drone if self.mine and n['device'] == self.mine['device'] and n['own_ip'] == self.mine['address']), None)
            other = [n for n in drone if n is not mine]
            if other:
                self.offer = None
                return self._take_away() if mine else False                      # the cable is plugged in: one way only
            if mine or any(self._drone_route(r) for r in routes):
                self.offer = None
                return False
            for n in nets:
                if n['kind'] != 'router' or n['router'] in self.off:
                    continue
                back = bool(self.mine and self.mine['router'] == n['router'] and self.mine['device'] == n['device'])
                if (armed and not back) or not (back or n['known']):
                    continue
                if not back and self.clock() - self.asked.get(n['device'], -1e9) < ASK_S:
                    continue
                self.asked[n['device']] = self.clock()
                # Every MK15 on the router's Wi-Fi answers for 192.168.144.20 too: that is the controller itself, not a drone.
                heard = {ip: mac for ip, mac in self.system.who_has(n['device'], DRONE).items() if mac not in n['mk15']}
                if heard or n['hint']:
                    return self._add(n['device'], n['router'])
            if not any(n['hint'] for n in nets):
                self.offer = None
            return False

    @staticmethod
    def _drone_route(route):
        try:
            return ipaddress.ip_network(route['network'], strict=False).overlaps(osnet.SIYI_NET)
        except (KeyError, ValueError):
            return False

    def free(self, device):
        """The first ground station address that nobody on this network has, or None."""
        taken = self.system.who_has(device, OWN)
        return next((a for a in OWN if a not in taken), None)

    def _add(self, device, router):
        address = self.free(device)
        why = TAKEN if address is None else 'Switched off here' if not allowed() else \
            self.system.second_address(device, address + '/24')
        if why:
            self.offer, self.error = dict(device=device, router=router), why
            return False
        self.mine, self.offer, self.error = dict(device=device, address=address, router=router), None, ''
        self._save()
        print(f'network: {address} added to {device}, a drone answers on this router', flush=True)
        return True

    def _take_away(self):
        mine, self.mine = self.mine, None
        self._save()
        if mine and allowed():
            why = self.system.second_address(mine['device'], mine['address'] + '/24', on=False)
            print(f"network: {mine['address']} {'stays on' if why else 'taken away from'} {mine['device']} {why}", flush=True)
        return bool(mine)

    # ------------------------------------------------------------------------------------------- by hand
    def switch_off(self):
        """The operator does not want it on this router: taken away, and not added there again."""
        with self.lock:
            router = (self.mine or self.offer or {}).get('router')
            if router and router not in self.off:
                self.off.append(router)
            self.offer = None
            self._take_away()
            self._save()
        return dict(ok=True, text='This computer keeps only its first address. The HM30 on this router stays out of reach.')

    def wanted(self, router):
        """The operator wants it on this router again: the next look adds it, if a drone answers there."""
        with self.lock:
            self.off = [r for r in self.off if r != router]
            self.declined = None
            self.asked.clear()
            self._save()
        return dict(ok=True, text='The program looks for the HM30 on this router again.')

    def done_by_admin(self, device, address, router):
        with self.lock:
            self.mine, self.offer, self.error = dict(device=device, address=address, router=router), None, ''
            self._save()

    def close(self):
        with self.lock:
            if self.mine and not self.system.WINDOWS:            # Windows would ask an administrator again: it ends with its restart
                self._take_away()
