import { expect, test } from '@playwright/test';

const size = async (page: import('@playwright/test').Page) => {
  const [w, h] = (await page.getByTestId('frame-size').textContent())!.split('×').map(Number);
  return { w, h };
};

test('Scene パネルの大きさに描画解像度が追従し、倍率で切り替わる', async ({ page }) => {
  await page.setViewportSize({ width: 1200, height: 800 });
  await page.goto('/');
  await page.getByLabel('解像度').selectOption('1');
  const view = page.getByTestId('scene-view');
  await expect.poll(async () => {
    const b = (await view.boundingBox())!;
    const s = await size(page);
    return Math.abs(s.w - b.width) <= 8 && Math.abs(s.h - b.height) <= 8;
  }, { timeout: 20000 }).toBe(true);   // 最初の描画は描画カーネルの準備を待つ (CPU では遅い)

  // 50% にすると半分
  const full = await size(page);
  await page.getByLabel('解像度').selectOption('0.5');
  await expect.poll(async () => (await size(page)).w, { timeout: 20000 }).toBeLessThanOrEqual(Math.ceil(full.w / 2 / 8) * 8);   // 既定の待ち時間では負荷の高いときに足りない

  // ウィンドウを小さくすると追従
  await page.getByLabel('解像度').selectOption('1');
  await page.setViewportSize({ width: 900, height: 600 });
  await expect.poll(async () => {
    const b = (await view.boundingBox())!;
    const s = await size(page);
    return Math.abs(s.w - b.width) <= 8 && Math.abs(s.h - b.height) <= 8;
  }, { timeout: 20000 }).toBe(true);
});
