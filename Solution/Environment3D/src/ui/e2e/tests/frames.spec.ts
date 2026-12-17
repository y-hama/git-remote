import { expect, test } from '@playwright/test';

test('Scene ビューにバックエンドの画像が表示され、再生中は連番が増え続ける (V02-3)', async ({ page }) => {
  await page.goto('/');
  await expect(page.getByTestId('connection')).toHaveText('接続済み');
  await expect.poll(async () => Number(await page.getByTestId('frame-seq').textContent())).toBeGreaterThan(0);
  await expect(page.getByTestId('frame-size')).not.toHaveText('0×0');
  // 中央は座標軸の交点付近 (灰色の床以外の色) か床。真っ黒ではない
  const rgb = (await page.getByTestId('frame-center').getAttribute('data-rgb'))!.split(',').map(Number);
  expect(rgb.reduce((a, b) => a + b, 0)).toBeGreaterThan(60);
  // 画面 (WebGL2 のキャンバス) にも描かれている
  const shot = await page.getByTestId('image-layer').screenshot();
  expect(shot.length).toBeGreaterThan(1000);

  await page.getByRole('button', { name: '再生' }).click();
  const seq1 = Number(await page.getByTestId('frame-seq').textContent());
  await expect.poll(async () => Number(await page.getByTestId('frame-seq').textContent()), { timeout: 10_000 }).toBeGreaterThan(seq1 + 5);
  await page.getByRole('button', { name: '一時停止' }).click();
});
