"""Keeps the tests away from other programs' serial ports (2026-12-24).

The radio tests make pseudo-terminals (/dev/pts/N). Another GCS on this computer with an old /dev/pts/3 saved as a
drone link opens and locks whatever gets that number, reads its bytes, and the test fails at random. So every test
process first takes the low numbers itself and holds them; the tests then get numbers nobody else asks for.
"""
import os
import sys

RESERVED = []


os.environ['AERIXIS_NETWORK_CHANGES'] = '0'                 # no test may give this computer another address (backend/drone_net.py)


def pytest_configure(config):
    if sys.platform == 'win32':
        return
    import pty
    for _ in range(24):
        try:
            RESERVED.extend(pty.openpty())
        except OSError:
            break


def pytest_unconfigure(config):
    while RESERVED:
        try:
            os.close(RESERVED.pop())
        except OSError:
            pass
