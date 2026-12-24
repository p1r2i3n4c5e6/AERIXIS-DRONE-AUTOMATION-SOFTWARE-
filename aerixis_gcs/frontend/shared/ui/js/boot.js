// Runs before the first paint (classic script, in <head>): theme, hidden functions of the chosen hardware and the
// message when a part of the page does not load. A file of its own because the page allows no inline scripts.
(function () {
  const root = document.documentElement;
  const read = key => { try { return JSON.parse(localStorage.getItem('as2gcs.' + key)); } catch (e) { return null; } };
  try {
    // Appearance (appearance.js): mode light / dark / midnight / system, own accent, one colour, or one per page.
    const a = read('appearance') || {};
    let mode = a.mode || read('theme') || 'dark';
    if (mode === 'system') mode = matchMedia('(prefers-color-scheme: dark)').matches ? 'dark' : 'light';
    root.dataset.theme = mode === 'light' ? 'light' : 'dark';
    if (mode === 'midnight') root.dataset.shade = 'midnight';
    const accent = !a.accent || (!read('hallmarkMoved') && a.accent === 'multi') ? 'hallmark' : a.accent;
    if (accent === 'hallmark' || accent === 'multi') root.dataset.accent = accent;
    else { root.dataset.accent = 'single'; root.style.setProperty('--theme-accent', accent); }
    // Settings -> Hardware: what this set-up does not have (the server confirms it a moment later, session.js).
    const off = read('hardwareOff');
    if (Array.isArray(off)) { root.dataset.off = off.join(' '); root.classList.toggle('still', off.includes('motion')); }
  } catch (e) { root.dataset.theme = 'dark'; }
  addEventListener('error', e => {
    const src = e.target && e.target.tagName === 'SCRIPT' ? e.target.getAttribute('src') || '' : '';
    if (!src || !window.AerixisSplash) return;
    if (src.includes('leaflet')) AerixisSplash.step('maps', 'warn', 'map library missing');
    else if (src.includes('main.js')) AerixisSplash.fail('The interface could not start', 'ui/js/main.js did not load from the GCS server.');
  }, true);
})();
