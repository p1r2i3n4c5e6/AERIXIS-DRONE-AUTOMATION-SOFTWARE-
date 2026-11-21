import { createRoot } from 'react-dom/client';
import '@fontsource/host-grotesk/400.css';
import '@fontsource/host-grotesk/500.css';
import '@fontsource/atkinson-hyperlegible-mono/400.css';
import '@fontsource/atkinson-hyperlegible-mono/500.css';
import './styles/app.css';
import App from './App.jsx';

// No StrictMode: its double mount leaves drei's <Html> drone labels empty (React 19, drei 10).
createRoot(document.getElementById('root')).render(<App />);
