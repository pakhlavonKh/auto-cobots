import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';

// `npm run dev`: http://127.0.0.1:5173, /api proxied to the backend on 127.0.0.1:8000.
// `npm run build`: dist/, served by the backend at http://127.0.0.1:8000/.
export default defineConfig({
  plugins: [react()],
  server: {
    host: '127.0.0.1',
    port: 5173,
    proxy: { '/api': 'http://127.0.0.1:8000' },
  },
  build: { outDir: 'dist', emptyOutDir: true, chunkSizeWarningLimit: 1000 },
  test: {
    environment: 'jsdom',
    include: ['src/**/*.test.{js,jsx}'],
  },
});
