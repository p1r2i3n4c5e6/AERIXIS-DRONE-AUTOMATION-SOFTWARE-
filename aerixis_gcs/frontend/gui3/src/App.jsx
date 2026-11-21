// GUI 3 shell: a sidebar of destinations (it collapses to a menu under 60rem), the page in the
// rest. The page lives in the URL hash, so a reload or a shared link opens the same page.
import { useEffect, useState } from 'react';
import Icon from './Icon.jsx';
import { ToastHost } from './ui.jsx';
import FlightControls from './FlightControls.jsx';
import Operations from './pages/Operations.jsx';
import Connect from './pages/Connect.jsx';
import Plan from './pages/Plan.jsx';
import Upload from './pages/Upload.jsx';

const PAGES = { operations: Operations, connect: Connect, plan: Plan, upload: Upload };
const OWN = [['operations', 'Operations', 'live'], ['connect', 'Connect', 'link'], ['plan', 'Plan mission', 'map'], ['upload', 'Upload and start', 'upload']];
// Not rebuilt in GUI 3 yet: these open the same page in GUI 1.
const IN_GUI1 = [['ready', 'Readiness', 'shield'],
  ['logs', 'Logs and records', 'logs'], ['diagnosis', 'Diagnosis', 'wave']];

// #page or #page/sub (for example #plan/3d: the Plan page with its 3D view).
const route = () => { const [id, sub = ''] = location.hash.slice(1).split('/'); return PAGES[id] ? { id, sub } : { id: 'operations', sub: '' }; };
const current = () => route().id;

export default function App() {
  const [page, setPage] = useState(current);
  const [sub, setSub] = useState(() => route().sub);
  const [menu, setMenu] = useState(false);
  useEffect(() => {
    const on = () => { const r = route(); setPage(r.id); setSub(r.sub); setMenu(false); };
    window.addEventListener('hashchange', on);
    return () => window.removeEventListener('hashchange', on);
  }, []);
  useEffect(() => { document.title = `${OWN.find(p => p[0] === page)[1]}, AERIXIS`; }, [page]);
  const go = id => { location.hash = '#' + id; };
  const Page = PAGES[page];

  return (
    <ToastHost>
      <div className={`shell ${menu ? 'menu-open' : ''}`}>
        <header className="topbar">
          <button className="btn btn--ghost btn--icon menu-btn" onClick={() => setMenu(m => !m)} aria-expanded={menu} aria-controls="nav" aria-label="Menu">
            <Icon name={menu ? 'close' : 'menu'} />
          </button>
          <a className="wordmark" href="#operations">
            <img src="/ui/brand/aerixis-icon.svg" alt="" width="24" height="24" />
            <span>AERIXIS</span>
          </a>
        </header>
        <nav id="nav" className="sidebar" aria-label="Pages">
          <a className="wordmark wordmark--side" href="#operations">
            <img src="/ui/brand/aerixis-icon.svg" alt="" width="28" height="28" />
            <span>AERIXIS</span>
          </a>
          <ul>
            {OWN.map(([id, title, ic]) => (
              <li key={id}><a href={'#' + id} className="nav-link" aria-current={page === id ? 'page' : undefined}><Icon name={ic} /><span>{title}</span></a></li>
            ))}
          </ul>
          <p className="nav-group">In GUI 1 for now</p>
          <ul>
            {IN_GUI1.map(([id, title, ic]) => (
              <li key={id}><a href={'/#' + id} className="nav-link nav-link--out"><Icon name={ic} /><span>{title}</span></a></li>
            ))}
          </ul>
          <FlightControls go={go} />
          <div className="nav-foot">
            <a href="/">Switch to GUI 1</a>
            <a href="/gui2/">Switch to GUI 2</a>
          </div>
        </nav>
        <main className="main" id="main"><Page go={go} sub={sub} /></main>
      </div>
    </ToastHost>
  );
}
