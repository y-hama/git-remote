import { expect, test } from '@playwright/test';

test('全パネルが表示され、配置が保存され、初期化で戻る', async ({ page }) => {
  await page.goto('/');
  for (const name of ['Scene', 'Hierarchy', 'Inspector', 'Console', 'グラフ', '近似']) {
    await expect(page.locator('.dv-tab', { hasText: name })).toHaveCount(1);
  }
  await expect(page.getByTestId('scene-view')).toBeVisible();
  await expect(page.getByTestId('panel-console')).toBeVisible();

  // グラフのタブを閉じる → 再読み込みしても閉じたまま
  const graphsTab = page.locator('.dv-tab', { hasText: 'グラフ' });
  await graphsTab.hover();
  await graphsTab.locator('.dv-default-tab-action').click();
  await expect(page.locator('.dv-tab', { hasText: 'グラフ' })).toHaveCount(0);
  await page.reload();
  await expect(page.getByTestId('scene-view')).toBeVisible();
  await expect(page.locator('.dv-tab', { hasText: 'グラフ' })).toHaveCount(0);

  // 表示 → レイアウトを初期化
  await page.getByText('表示', { exact: true }).click();
  await page.getByRole('button', { name: 'レイアウトを初期化' }).click();
  await expect(page.locator('.dv-tab', { hasText: 'グラフ' })).toHaveCount(1);
});
