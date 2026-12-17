import { expect, test } from '@playwright/test';

test('時間倍率を自由入力で変えられ、範囲外は制限される', async ({ page }) => {
  await page.goto('/');
  await expect(page.getByTestId('connection')).toHaveText('接続済み');
  const input = page.getByLabel('時間倍率');
  await input.fill('3.5');
  await input.press('Enter');
  await expect(page.getByTestId('scene-view')).toContainText('時間倍率 3.50x');
  await input.fill('1000');
  await input.press('Enter');
  await expect(input).toHaveValue('100');
  await expect(page.getByTestId('scene-view')).toContainText('時間倍率 100.00x');
  await input.fill('1');
  await input.press('Enter');
  await expect(page.getByTestId('scene-view')).toContainText('時間倍率 1.00x');
});

test('診断パネル (Console / グラフ / 近似) を切り替えて表示できる', async ({ page }) => {
  await page.goto('/');
  await page.locator('.dv-tab', { hasText: 'グラフ' }).click();
  await expect(page.getByTestId('panel-graphs')).toBeVisible();
  await page.locator('.dv-tab', { hasText: '近似' }).click();
  await expect(page.getByTestId('panel-approximations')).toContainText('使用中の近似はありません');
  await page.locator('.dv-tab', { hasText: 'Console' }).click();
  await expect(page.getByTestId('panel-console')).toBeVisible();
});
