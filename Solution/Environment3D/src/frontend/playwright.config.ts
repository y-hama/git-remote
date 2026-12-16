import { defineConfig } from '@playwright/test';

// 開発環境 (Linux) では事前導入済みの Chromium を使う。Windows では `npx playwright install chromium` で導入したものを使う
const executablePath = process.env.PW_CHROMIUM_PATH;

export default defineConfig({
  testDir: 'tests/e2e',
  use: { trace: 'off', launchOptions: executablePath ? { executablePath } : {} },
});
