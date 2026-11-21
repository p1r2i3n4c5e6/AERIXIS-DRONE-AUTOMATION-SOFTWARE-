// Small shared pieces: chips (state only), toasts, the confirm dialog, the four data states.
import { createContext, useCallback, useContext, useEffect, useRef, useState } from 'react';

export function Chip({ kind = '', children, title }) {
  const text = typeof children === 'string' ? children.charAt(0).toUpperCase() + children.slice(1) : children;
  return <span className={`chip ${kind ? 'chip--' + kind : ''}`} title={title}>{text}</span>;
}

const ToastContext = createContext(() => {});
export const useToast = () => useContext(ToastContext);

export function ToastHost({ children }) {
  const [items, setItems] = useState([]);
  const push = useCallback((title, text = '', kind = '') => {
    const id = Math.random().toString(36).slice(2);
    setItems(list => [...list.slice(-3), { id, title, text, kind }]);
    setTimeout(() => setItems(list => list.filter(t => t.id !== id)), kind === 'bad' ? 9000 : 5000);
  }, []);
  return (
    <ToastContext.Provider value={push}>
      {children}
      <div className="toasts" role="status" aria-live="polite">
        {items.map(t => (
          <div key={t.id} className={`toast ${t.kind ? 'toast--' + t.kind : ''}`}>
            <b>{t.title}</b>{t.text ? <span>{t.text}</span> : null}
          </div>
        ))}
      </div>
    </ToastContext.Provider>
  );
}

/** A native <dialog>: the last answer for a destructive step that cannot be undone. */
export function useConfirm() {
  const [ask, setAsk] = useState(null);
  const ref = useRef(null);
  useEffect(() => { if (ask && ref.current && !ref.current.open) ref.current.showModal(); }, [ask]);
  const confirm = useCallback((title, text, ok = 'Confirm', danger = false) =>
    new Promise(resolve => setAsk({ title, text, ok, danger, resolve })), []);
  const close = value => { ref.current?.close(); ask?.resolve(value); setAsk(null); };
  const dialog = ask ? (
    <dialog ref={ref} className="dialog" onCancel={e => { e.preventDefault(); close(false); }}>
      <h3>{ask.title}</h3>
      <p>{ask.text}</p>
      <div className="row row--end">
        <button className="btn" onClick={() => close(false)}>Cancel</button>
        <button className={`btn ${ask.danger ? 'btn--danger' : 'btn--primary'}`} onClick={() => close(true)} autoFocus>{ask.ok}</button>
      </div>
    </dialog>
  ) : null;
  return [confirm, dialog];
}

export function Skeleton({ rows = 3 }) {
  return <div className="skeleton" aria-busy="true" aria-label="Loading">{Array.from({ length: rows }, (_, i) => <span key={i} />)}</div>;
}

export function ServerDown({ error }) {
  return (
    <div className="state state--bad" role="alert">
      <b>The ground station server is not answering.</b>
      <span>Start it with start_gcs.sh (or the AERIXIS app icon), then this page reconnects by itself.</span>
      {error ? <span className="measured">{String(error.message || error)}</span> : null}
    </div>
  );
}
