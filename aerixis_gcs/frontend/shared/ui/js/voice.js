// Spoken call-outs (2026-12-24): the computer says warnings aloud, so the operator can keep looking at the drone.
// It speaks what already appears as a notification, nothing else. Off until switched on (Settings -> Voice).
// Offline voices come first: the browser's own (Windows), else the speech engine of this computer (Linux, backend/speech.py).
// Online voices are the last choice, because they are silent in the field.
import { api, notes, prefs, toast } from './core.js';
import { session } from './session.js';

const DEFAULT = { on: false, level: 'important', volume: 1, rate: 1, voice: '' };
const LEVELS = { important: ['bad', 'warn'], all: ['bad', 'warn', 'ok'] };
const REPEAT_MS = 20000;
export const COMPUTER = 'computer';

/** Notification text as a person would say it. */
export function spoken(text) {
  return String(text || '').replace(/\bRTL\b/g, 'return to launch').replace(/\bGCS\b/g, 'ground station').replace(/\bdrone(\d)/gi, 'drone $1').replace(/\bres(\d)\b/gi, 'rescue $1')
    .replace(/%/g, ' percent').replace(/(\d)\s?m\b/g, '$1 metres').replace(/(\d)\s?s\b/g, '$1 seconds').replace(/[·|]/g, ',').replace(/[—–]/g, ', ').replace(/_/g, ' ').replace(/\s+/g, ' ').trim();
}

const said = new Map(), SILENT = 'Warnings are not spoken';

export const voice = {
  supported: typeof speechSynthesis !== 'undefined',
  settings: { ...DEFAULT, ...prefs.get('voice', {}) },
  set(change) { this.settings = { ...this.settings, ...change }; prefs.set('voice', this.settings); if (!this.settings.on && this.supported) speechSynthesis.cancel(); },
  /** English voices of this browser, offline ones first. Linux lists hundreds of variants of each, named with a plus. */
  voices() { return this.supported ? speechSynthesis.getVoices().filter(v => /^en/i.test(v.lang) && !v.name.includes('+')).sort((a, b) => b.localService - a.localService) : []; },
  get computer() { return !!session.data?.speech; },
  /** Who speaks: the chosen voice, else the best offline one, else an online one. null = nobody can. */
  source() {
    const all = this.voices(), wish = this.settings.voice;
    if (wish === COMPUTER && this.computer) return COMPUTER;
    return all.find(v => v.name === wish) || all.find(v => v.localService) || (this.computer ? COMPUTER : all[0]) || null;
  },
  say(text, urgent = false) {
    if (!text) return;
    const from = this.source(), { volume, rate } = this.settings;
    const computer = () => api('/api/speak', { text: spoken(text), volume, rate, urgent }).catch(e => this.failed(e.message));
    if (!from) { this.failed('This computer has no voice: see Settings, Voice.'); return; }
    if (from === COMPUTER) { computer(); return; }
    if (urgent) speechSynthesis.cancel();                  // a new alarm does not wait behind older messages
    const u = new SpeechSynthesisUtterance(spoken(text));
    Object.assign(u, { voice: from, lang: from.lang, volume, rate });
    u.onerror = e => { if (!['interrupted', 'canceled'].includes(e.error)) this.computer ? computer() : this.failed(from.localService ? e.error : 'This voice needs the internet.'); };
    speechSynthesis.speak(u);
  },
  /** Nobody should wait for a warning that cannot be heard. At most once a minute, and not spoken itself. */
  failed(why) {
    if (Date.now() - (this.told || 0) < 60000) return;
    this.told = Date.now(); said.set(SILENT, Date.now() + 1e12);
    toast(SILENT, why, 'warn', 9000);
  },
};

let last = notes.list[0]?.t || 0;
notes.listeners.add(() => {
  const n = notes.list[0];
  if (!n || n.t <= last) return;
  last = n.t;
  if (!voice.settings.on || !LEVELS[voice.settings.level]?.includes(n.kind)) return;
  if (Date.now() - (said.get(n.title) || 0) < REPEAT_MS) return;
  said.set(n.title, Date.now());
  voice.say(n.title, n.kind === 'bad');
});
