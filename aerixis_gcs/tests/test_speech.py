"""Spoken warnings (2026-12-24): they must be heard without internet, and a voice that fails must say so on the screen.
A small script stands in for the speech engine: nothing is spoken here."""
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / d) for d in ('backend', 'as2_link')]
import gatekeeper  # noqa: E402
import speech  # noqa: E402
from accounts import Accounts  # noqa: E402

linux = pytest.mark.skipif(os.name == 'nt', reason='Windows browsers bring their own voices')


@pytest.fixture
def engine(tmp_path, monkeypatch):
    folder = tmp_path / 'bin'
    folder.mkdir()
    program = folder / 'spd-say'
    program.write_text(f'#!/bin/sh\nprintf "%s\\n" "$@" > "{tmp_path}/said"\nexit $(cat "{tmp_path}/result" 2>/dev/null || echo 0)\n')
    program.chmod(0o755)
    monkeypatch.setenv('PATH', f'{folder}:{os.environ["PATH"]}')
    return tmp_path


@linux
def test_the_text_is_only_ever_text(engine):
    mark = engine / 'ran'
    speech.say(f'--version; touch {mark} $(touch {mark})\nBattery\t30 percent', volume=1, rate=1, urgent=True)
    said = (engine / 'said').read_text().splitlines()
    assert said[-2:] == ['--', f'--version; touch {mark} $(touch {mark}) Battery 30 percent'], 'one argument behind "--"'
    assert not mark.exists(), 'never a command'
    assert said[said.index('-P') + 1] == 'important' and said[said.index('-i') + 1] == '100' and said[said.index('-r') + 1] == '0'
    speech.say('x' * 5000, volume='loud', rate=99)
    said = (engine / 'said').read_text().splitlines()
    assert len(said[-1]) == speech.LONGEST and said[said.index('-P') + 1] == 'message' and -100 <= int(said[said.index('-r') + 1]) <= 100


@linux
def test_an_engine_that_fails_is_reported(engine, monkeypatch):
    (engine / 'result').write_text('1')
    with pytest.raises(ValueError, match='does not answer'):
        speech.say('hello')
    with pytest.raises(ValueError, match='Nothing'):
        speech.say(' \n ')
    monkeypatch.setenv('PATH', str(engine / 'nowhere'))
    assert not speech.available()
    with pytest.raises(ValueError, match='no speech engine'):
        speech.say('hello')


def test_only_the_ground_station_computer_can_make_it_speak(tmp_path):
    gate = gatekeeper.Gatekeeper(Accounts(tmp_path, lambda: False), own_addresses=lambda: {'192.168.1.5'})
    with pytest.raises(gatekeeper.Refused) as refused:
        gate.check('POST', '/api/speak', {'Host': '192.168.1.5:8765', 'X-AS2-GCS': '1'}, '192.168.1.77', request={'text': 'boo'})
    assert refused.value.code == 'local'
    assert gate.check('POST', '/api/speak', {'Host': 'localhost:8765', 'X-AS2-GCS': '1'}, '127.0.0.1', request={'text': 'hello'})['local']


PAGE = r'''
const calls = [], shown = [];
globalThis.sent = calls; globalThis.shown = shown;
globalThis.SpeechSynthesisUtterance = class { constructor(text) { this.text = text; } };
let list = [];
globalThis.speechSynthesis = { getVoices: () => list, cancel() {}, speak(u) { calls.push(['browser', u.voice.name, u.text]); if (globalThis.breaks) u.onerror({ error: globalThis.breaks }); } };
const { voice } = await import('./voice.js'), { session } = await import('./session.js');
const local = { name: 'Microsoft David', lang: 'en-US', localService: true }, online = { name: 'Google US English', lang: 'en-US', localService: false };
const tick = () => new Promise(r => setTimeout(r, 5));
const out = {};
const play = async (name, voices, speech, settings = {}, breaks = '') => {
  list = voices; session.data = { speech }; voice.settings = { on: true, level: 'important', volume: 1, rate: 1, voice: '', ...settings };
  globalThis.breaks = breaks; voice.told = 0; calls.length = shown.length = 0;
  voice.say('drone1 battery 30%', true); await tick(); voice.say('RTL', true); await tick();
  out[name] = { calls: calls.map(c => c.slice(0, 2).join(' ')), text: calls[0]?.at(-1), shown: shown.length };
};
await play('windows', [online, local], false);
await play('linux chrome', [], true);
await play('online and computer', [online], true);
await play('only online', [online], false);
await play('online, no internet', [online], false, {}, 'network');
await play('chosen online, no internet', [online], true, { voice: online.name }, 'network');
await play('nobody', [], false);
await play('stopped by the next one', [local], false, {}, 'interrupted');
list = [online, { ...local, name: 'English+Andrea' }, local]; out.names = voice.voices().map(v => v.name);
console.log(JSON.stringify(out));
'''


@pytest.mark.skipif(not shutil.which('node'), reason='needs node')
def test_who_speaks(tmp_path):
    shutil.copy(ROOT / 'frontend/shared/ui/js/voice.js', tmp_path / 'voice.js')
    (tmp_path / 'package.json').write_text('{"type": "module"}')
    (tmp_path / 'session.js').write_text('export const session = { data: null };')
    (tmp_path / 'core.js').write_text('''export const prefs = { get: (k, d) => d, set() {} };
export const notes = { list: [], listeners: new Set() };
export const api = async (path, body) => { globalThis.sent.push([path, body.urgent, body.text]); };
export const toast = (...words) => globalThis.shown.push(words);''')
    (tmp_path / 'page.js').write_text(PAGE)
    done = subprocess.run(['node', 'page.js'], cwd=tmp_path, capture_output=True, text=True, timeout=30)
    assert done.returncode == 0, done.stderr
    got = json.loads(done.stdout)
    browser, computer = 'browser Microsoft David', '/api/speak true'
    assert got['windows']['calls'] == [browser] * 2 and got['windows']['text'] == 'drone 1 battery 30 percent'
    assert got['linux chrome']['calls'] == [computer] * 2 and got['online and computer']['calls'] == [computer] * 2, 'offline before online'
    assert got['only online'] == dict(calls=['browser Google US English'] * 2, text='drone 1 battery 30 percent', shown=0)
    assert got['online, no internet']['shown'] == 1 and got['nobody'] == dict(calls=[], shown=1), 'said on the screen, once'
    assert got['chosen online, no internet']['calls'][:2] == ['browser Google US English', computer]
    assert got['chosen online, no internet']['shown'] == 0 and got['stopped by the next one']['shown'] == 0
    assert got['names'] == ['Microsoft David', 'Google US English']
