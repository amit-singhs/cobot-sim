import { defineConfig } from 'vite';

// The viewer imports the shared simulation core from ../core.
// In `npm run dev`, API calls are proxied to the local runtime (default :8090).
const apiTarget = process.env.COBOT_API_TARGET || 'http://localhost:8090';

export default defineConfig({
  server: {
    port: 5173,
    fs: { allow: ['..'] },
    proxy: {
      '/api': apiTarget,
      '/viewer-config.json': apiTarget,
    },
  },
  build: {
    target: 'es2022',
    outDir: 'dist',
    emptyOutDir: true,
    chunkSizeWarningLimit: 1500,
  },
});
