import { expect, test } from '@playwright/test';

test('接続して再生・一時停止できる', async ({ page }) => {
  await page.goto('/');
  await expect(page.getByTestId('connection')).toHaveText('接続済み');
  await expect(page.getByTestId('sim-status')).toHaveText('準備完了');
  await page.getByRole('button', { name: '再生' }).click();
  await expect(page.getByTestId('sim-status')).toHaveText('実行中');
  await expect.poll(async () => Number(await page.getByTestId('sim-step').textContent())).toBeGreaterThan(10);
  await page.getByRole('button', { name: '一時停止' }).click();
  await expect(page.getByTestId('sim-status')).toHaveText('一時停止');
  await page.getByRole('button', { name: 'リセット' }).click();
  await expect(page.getByTestId('sim-step')).toHaveText('0');
});
