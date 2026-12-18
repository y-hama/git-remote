import { expect, test } from '@playwright/test';

test('接続して再生・一時停止・リセットでき、ボタンの有効/無効が切り替わる', async ({ page }) => {
  await page.goto('/');
  await expect(page.getByTestId('connection')).toHaveText('接続済み');
  await expect(page.getByTestId('sim-status')).toHaveText('準備完了');
  const play = page.getByRole('button', { name: '再生' });
  const pause = page.getByRole('button', { name: '一時停止' });
  await expect(pause).toBeDisabled();
  await play.click();
  await expect(page.getByTestId('sim-status')).toHaveText('実行中');
  await expect(play).toBeDisabled();
  await expect.poll(async () => Number(await page.getByTestId('sim-step').textContent())).toBeGreaterThan(10);
  // 処理時間の内訳 (S13-T01) が Graphs パネルに出る
  await expect(page.getByTestId('timings')).toBeAttached();   // Graphs パネルは別のタブの裏にあることがある
  await expect(page.getByTestId('timings-physics')).toHaveText(/^\d+\.\d\d$/);
  await pause.click();
  await expect(page.getByTestId('sim-status')).toHaveText('一時停止');
  await page.getByRole('button', { name: 'リセット' }).click();
  await expect(page.getByTestId('sim-step')).toHaveText('0');
});
