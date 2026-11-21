// GUI 3 build. The GCS server (backend/server.py) serves dist/ at /gui3/, so every asset URL
// starts with /gui3/. `npm run dev` proxies /api (and GUI 1's shared /ui, /vendor files) to the GCS on port 8765.
import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';

export default defineConfig({
  base: '/gui3/',
  plugins: [react()],
  server: { port: 5173, proxy: Object.fromEntries(['/api', '/ui', '/vendor', '/data'].map(p => [p, 'http://127.0.0.1:8765'])) },
  build: { outDir: 'dist', emptyOutDir: true, chunkSizeWarningLimit: 1500 },
});
