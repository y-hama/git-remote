import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';

// 開発時はバックエンド (ヘッドレスホスト, 既定 5170) へ WebSocket を転送し、本番と同じく同一配信元で接続できるようにする
const backend = process.env.ENV3D_BACKEND ?? 'http://127.0.0.1:5170';

export default defineConfig({
  plugins: [react()],
  server: { proxy: { '/ws': { target: backend, ws: true } } },
  build: { outDir: 'dist', emptyOutDir: true },
  test: { environment: 'jsdom', include: ['tests/unit/**/*.test.ts?(x)'] },
});
