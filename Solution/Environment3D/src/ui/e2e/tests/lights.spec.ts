import { expect, test } from '@playwright/test';
import { openSide, sideEntity, sideSend } from './side';

const sideRender = (page: import('@playwright/test').Page) =>
  page.evaluate(() => ((window as unknown as { sideScene?: { render?: Record<string, unknown> } }).sideScene?.render ?? null));

test('S04-T03: 光源を作成して Inspector で編集し、物体を選ばないときは描画の設定 (トーンマッピング・露出・格子) を変えられる', async ({ page }) => {
  await page.goto('/');
  await expect.poll(async () => Number(await page.getByTestId('frame-seq').textContent())).toBeGreaterThan(0);
  await openSide(page);
  await sideSend(page, 'scene.new', {});
  const hier = page.getByTestId('panel-hierarchy');
  const insp = page.getByTestId('panel-inspector');

  // 光源の作成 → 光源の欄
  await hier.getByRole('button', { name: '作成' }).click();
  await page.getByRole('menuitem', { name: '点光源 を作成' }).click();
  await expect.poll(async () => (await sideEntity(page, '点光源'))?.components.Light?.kind).toBe('point');
  const light = insp.getByTestId('component-Light');
  await expect(light).toBeVisible();
  await expect(light.getByLabel('種類')).toHaveValue('point');
  await expect(light.getByText('[W]')).toBeVisible();
  await light.getByLabel('放射束').fill('250');
  await light.getByLabel('放射束').press('Enter');
  await expect.poll(async () => (await sideEntity(page, '点光源'))?.components.Light?.power).toBe(250);
  await light.getByLabel('種類').selectOption({ label: 'スポットライト' });
  await expect.poll(async () => (await sideEntity(page, '点光源'))?.components.Light?.kind).toBe('spot');

  // 何も選ばない → 描画の設定
  // 何もない所のクリックで選択を外す
  const view = page.getByTestId('scene-view');
  const box = (await view.boundingBox())!;
  await page.mouse.click(box.x + box.width * 0.15, box.y + box.height * 0.85);
  const rs = insp.getByTestId('render-settings');
  await expect(rs).toBeVisible();
  await expect(rs.getByLabel('空', { exact: true })).toHaveCount(0);   // 空は描画の設定ではなく物体 (天球) で作る
  await rs.getByLabel('トーンマッピング').selectOption({ label: 'なし (切り詰め)' });
  await expect.poll(async () => (await sideRender(page))?.toneMapping).toBe('none');
  await rs.getByLabel('格子と座標軸').click();   // 値はサーバの返事で変わる (制御された欄)
  await expect.poll(async () => (await sideRender(page))?.showGrid).toBe(false);
  await rs.getByLabel('露出', { exact: true }).fill('6');
  await rs.getByLabel('露出', { exact: true }).press('Enter');
  await expect.poll(async () => (await sideRender(page))?.exposureEv).toBe(6);

  if (process.env.ENV3D_SHOT) {
    await page.waitForTimeout(1500);
    await page.screenshot({ path: `${process.env.ENV3D_SHOT}/lights.png` });
  }

  // 元に戻す (1 回で 1 項目)
  await page.keyboard.press('Control+z');
  await expect.poll(async () => (await sideRender(page))?.exposureEv).toBe(9);
  await page.keyboard.press('Control+z');
  await expect.poll(async () => (await sideRender(page))?.showGrid).toBe(true);
});
