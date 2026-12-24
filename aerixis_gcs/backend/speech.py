"""Spoken warnings from the ground station computer itself (2026-12-24).

Chrome on Linux has no voice unless it is started with an extra option, and its online voices are silent without internet.
The speech engine of the computer (speech-dispatcher, part of every Ubuntu desktop) works offline and with every browser.
Browsers on Windows bring offline voices of their own, so nothing is needed there.
"""
import shutil
import subprocess

PROGRAM = 'spd-say'
LONGEST = 300


def available():
    return shutil.which(PROGRAM) is not None


def _number(value, low, high):
    try:
        return min(high, max(low, float(value)))
    except (TypeError, ValueError):
        return 1.0


def say(text, volume=1.0, rate=1.0, urgent=False):
    """``volume`` 0.1 to 1 and ``rate`` 0.5 to 2 as the browser counts them. An urgent message stops the one being spoken."""
    text = ' '.join(''.join(c if c.isprintable() else ' ' for c in str(text or '')).split())[:LONGEST]
    if not text:
        raise ValueError('Nothing to say')
    if not available():
        raise ValueError('This computer has no speech engine')
    volume, rate = _number(volume, 0.1, 1), _number(rate, 0.5, 2)
    command = [PROGRAM, '-N', 'aerixis', '-l', 'en', '-P', 'important' if urgent else 'message', '-i', str(round(volume * 200 - 100)),
               '-r', str(round((rate - 1) * (64 if rate > 1 else 185))), '--', text]
    try:
        done = subprocess.run(command, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=4)
    except (OSError, subprocess.TimeoutExpired):
        done = None
    if done is None or done.returncode:
        raise ValueError('The speech engine of this computer does not answer')
    return dict(ok=True)
