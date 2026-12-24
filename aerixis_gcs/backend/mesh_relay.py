"""GCS relay for the drones' swarm mesh (2026-12-05).

The drones talk to each other directly (base-station IP mesh, LoRa as fallback). Over a fast IP radio link
such as SIYI HM30 the GCS can also carry their frames: every drone lists the GCS as one more mesh peer
("<gcs ip>:24900"), and this relay forwards each frame it receives to every OTHER drone it has heard from.
So two drones that cannot hear each other directly still exchange positions, geotags, lane progress and
delivery claims, through the GCS.

  * Frames are signed by the drones with the fleet key; the relay never reads, changes or signs them. It
    only forwards bytes, so it cannot forge a drone's message, and the drones verify every frame as usual.
  * A frame that reaches a drone both directly and through the relay is accepted once (the drone's
    receiver drops a transfer it already completed).
  * Members are learned from the frames themselves (address that sent a frame within MEMBER_TTL_S), plus
    optional fixed addresses. Datagrams larger than MAX_DATAGRAM are dropped.
  * It never sends anything of its own and never forwards a frame back to its sender.
"""
import socket
import threading
import time

import osnet

DEFAULT_PORT = 24900
MEMBER_TTL_S = 10.0
MAX_DATAGRAM = 1400
MAX_MEMBERS = 64


class MeshRelay:
    def __init__(self, port=DEFAULT_PORT, bind='0.0.0.0', fixed=()):
        self.port = int(port)
        self.bind = bind
        self.fixed = [self._addr(a) for a in fixed if a]
        self.members = {}          # (ip, port) -> dict(last=..., rx=..., tx=...)
        self.lock = threading.Lock()
        self.sock = None
        self.thread = None
        self.running = False
        self.error = ''
        self.started_at = None
        self.rx = self.tx = self.dropped = 0

    @staticmethod
    def _addr(text):
        host, _, port = str(text).strip().rpartition(':')
        return (host, int(port)) if host else (str(text).strip(), DEFAULT_PORT)

    def start(self):
        if self.running:
            return
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            osnet.claim_port(sock)
            sock.bind((self.bind, self.port))
            sock.settimeout(0.5)
        except OSError as exc:
            self.error = 'Relay port %d unavailable: %s' % (self.port, exc)
            return
        self.sock, self.running, self.error, self.started_at = sock, True, '', time.time()
        self.thread = threading.Thread(target=self._run, name='mesh-relay', daemon=True)
        self.thread.start()

    def stop(self):
        self.running = False
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None

    def _targets(self, sender, now):
        with self.lock:
            live = [a for a, m in self.members.items() if now - m['last'] <= MEMBER_TTL_S]
        return [a for a in dict.fromkeys(live + self.fixed) if a != sender]

    def _run(self):
        while self.running:
            try:
                data, sender = self.sock.recvfrom(65535)
            except (socket.timeout, ConnectionResetError):      # reset: Windows tells here that an earlier frame met a closed port
                continue
            except OSError:
                if self.running:
                    self.error = 'Relay socket closed'
                break
            now = time.monotonic()
            if len(data) > MAX_DATAGRAM:
                self.dropped += 1
                continue
            with self.lock:
                if sender not in self.members and len(self.members) >= MAX_MEMBERS:
                    self.members = {a: m for a, m in self.members.items() if now - m['last'] <= MEMBER_TTL_S}
                    if len(self.members) >= MAX_MEMBERS:
                        self.dropped += 1
                        continue
                m = self.members.setdefault(sender, dict(last=now, rx=0, tx=0, first=now))
                m['last'] = now
                m['rx'] += 1
                self.rx += 1
            for target in self._targets(sender, now):
                try:
                    self.sock.sendto(data, target)
                except OSError:
                    self.dropped += 1
                    continue
                with self.lock:
                    self.tx += 1
                    if target in self.members:
                        self.members[target]['tx'] += 1

    def status(self):
        now = time.monotonic()
        with self.lock:
            members = [dict(address='%s:%d' % a, age_s=round(now - m['last'], 1), rx=m['rx'], tx=m['tx'],
                            live=now - m['last'] <= MEMBER_TTL_S)
                       for a, m in sorted(self.members.items())]
        return dict(running=self.running, port=self.port, error=self.error, members=members,
                    live=sum(1 for m in members if m['live']), rx=self.rx, tx=self.tx, dropped=self.dropped,
                    fixed=['%s:%d' % a for a in self.fixed])
