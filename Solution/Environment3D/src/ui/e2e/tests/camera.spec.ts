import { expect, test } from '@playwright/test';

test('マウス操作でカメラが動き、背景の画像が描き直される', async ({ page }) => {
  await page.goto('/');
  await expect.poll(async () => Number(await page.getByTestId('frame-seq').textContent())).toBeGreaterThan(0);
  const view = page.getByTestId('scene-view');
  const box = (await view.boundingBox())!;
  const cx = box.x + box.width / 2, cy = box.y + box.height / 2;
  const seq0 = Number(await page.getByTestId('frame-seq').textContent());
  const rgb0 = await page.getByTestId('frame-center').getAttribute('data-rgb');

  // 右ドラッグ (視点回転) → 新しい画像が届き、中央の色が変わる (原点の軸から外れる)
  await page.mouse.move(cx, cy);
  await page.mouse.down({ button: 'right' });
  await page.mouse.move(cx + 150, cy - 80, { steps: 10 });
  await page.mouse.up({ button: 'right' });
  await expect.poll(async () => Number(await page.getByTestId('frame-seq').textContent())).toBeGreaterThan(seq0);
  await expect.poll(async () => page.getByTestId('frame-center').getAttribute('data-rgb')).not.toBe(rgb0);

  // ホイール (ズーム) でも描き直される
  const seq1 = Number(await page.getByTestId('frame-seq').textContent());
  await page.mouse.move(cx, cy);
  await page.mouse.wheel(0, -300);
  await expect.poll(async () => Number(await page.getByTestId('frame-seq').textContent())).toBeGreaterThan(seq1);
});
