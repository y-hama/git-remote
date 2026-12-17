import { cpSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { defineConfig } from '@playwright/test';

// 開発環境 (Linux) では事前導入済みの Chromium を使う。Windows では `npx playwright install chromium` で導入したものを使う
const executablePath = process.env.PW_CHROMIUM_PATH;
const port = Number(process.env.ENV3D_E2E_PORT ?? 5181);
// ヘッドレスホスト (Release ビルド済みであること) を起動し、ビルドしたフロント (dist) を配信させる
const hostDll = '../backend/Env3D.Host.Headless/bin/Release/net10.0/Env3D.Host.Headless.dll';

// シーンファイルの置き場はサンプルを一時フォルダへ写したもの (テストの保存でリポジトリを汚さない)。
// 設定はワーカーでも読まれるので、写すのは親プロセスだけ
const scenesDir = join(tmpdir(), `env3d-e2e-scenes-${port}`);
const exportsDir = join(tmpdir(), `env3d-e2e-exports-${port}`);
if (!process.env.TEST_WORKER_INDEX) {
  rmSync(scenesDir, { recursive: true, force: true });
  cpSync('../../scenes/samples', join(scenesDir, 'samples'), { recursive: true });
}

export default defineConfig({
  testDir: 'tests/e2e',
  // バックエンドは 1 つを共有し、描画解像度やカメラは全接続で共通なので、テストは 1 つずつ順に実行する
  workers: 1,
  fullyParallel: false,
  use: { baseURL: `http://127.0.0.1:${port}`, trace: 'off', launchOptions: executablePath ? { executablePath } : {} },
  webServer: {
    command: `npx vite build --logLevel warn && dotnet ${hostDll} --port ${port} --www dist --device cpu --scenes "${scenesDir}" --exports "${exportsDir}"`,
    url: `http://127.0.0.1:${port}/`,
    reuseExistingServer: false,
    timeout: 120_000,
  },
});
