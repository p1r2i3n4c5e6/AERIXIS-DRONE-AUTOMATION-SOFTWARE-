"""One answer to "which drones are there, and is one of them flying?" (2026-12-24).

The network scan, the updater and the sign-in all behave differently while a drone is armed: the scan stays silent, an
update is refused, and nobody is signed out. They all ask here, so they can never disagree.
"""
import time

KEEP_ARMED_S = 900.0        # a drone that was armed when its link dropped counts as flying this much longer


class SwarmFacts:
    def __init__(self, bridge=None, fleet=None, pairing=None, clock=time.monotonic):
        self.bridge, self.fleet, self.pairing, self.clock = bridge, fleet, pairing, clock
        self.armed_at = {}                  # drone id -> last time it was seen armed or on a mission

    @staticmethod
    def _armed(data):
        """True / False from the drone's own status, None when it does not say."""
        ros = data.get('ros') or {}
        said = [(ros.get('platform') or {}).get('armed'), (((ros.get('rescue') or {}).get('data') or {}).get('vehicle') or {}).get('armed')]
        arming = (((ros.get('links') or {}).get('fc') or {}).get('status') or {}).get('arming')
        if arming:
            said.append(str(arming).lower() == 'armed')
        said = [bool(s) for s in said if s is not None]
        return any(said) if said else None

    def drones(self):
        """[{drone_id, system_id, label, host, heard, armed, mission, paired, status, key}], one per drone."""
        out, systems = {}, {}
        if self.bridge is not None:
            now = self.clock()
            systems = {sid: now - e['last_rx'] for sid, e in list(self.bridge.systems.items()) if e.get('last_rx')}
        for row in (self.fleet.snapshot()['drones'] if self.fleet is not None else []):
            data = row.get('data') or {}
            sid = int(row.get('system_id') or 0) or None
            armed, mission = self._armed(data), bool(data.get('active'))
            fresh = bool(row.get('fresh'))
            if fresh and armed is False and not mission:
                self.armed_at.pop(row['drone_id'], None)
            elif armed or mission:
                if fresh or row['drone_id'] not in self.armed_at:
                    self.armed_at[row['drone_id']] = self.clock()
            out[row['drone_id']] = dict(drone_id=row['drone_id'], system_id=sid, label=row.get('label') or row['drone_id'], host=None,
                                        heard=fresh or systems.get(sid, 1e9) < 5.0, armed=bool(armed), mission=mission,
                                        listed=True, status='connected', key=None)
        for row in (self.pairing.snapshot()['drones'] if self.pairing is not None else []):
            entry = out.setdefault(row['drone_id'], dict(drone_id=row['drone_id'], system_id=row['system_id'], label=row['drone_id'], heard=False,
                                                         armed=False, mission=False, listed=False))
            entry.update(host=row.get('host') or entry.get('host'), status=row['status'], key=row['key'])
        return list(out.values())

    def flying(self):
        """The IDs of drones that are armed or on a mission; a lost link keeps a drone here for a while."""
        now = self.clock()
        self.drones()
        ids = {d for d, at in self.armed_at.items() if now - at < KEEP_ARMED_S}
        if self.bridge is not None and self.bridge.state.get('armed') and now - (self.bridge.state.get('last_seen') or 0) < KEEP_ARMED_S:
            ids.add('the connected drone')
        return sorted(ids)

    def busy(self):
        ids = self.flying()
        if not ids:
            return ''
        return (', '.join(ids) + (' is' if len(ids) == 1 else ' are') + ' armed: the scan is paused so the radio stays free.')
