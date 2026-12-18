import { expect, test } from '@playwright/test';

test('S05-T08: 表示を物理量の色分けに切り替えられる (速さ・応力・温度)', async ({ page }) => {
  await page.goto('/');
  await expect(page.getByTestId('connection')).toHaveText('接続済み');
  const select = page.getByLabel('表示', { exact: true });
  await expect(select).toBeVisible();
  await expect(select.locator('option')).toHaveText(['通常', '速さ', '応力 (フォン・ミーゼス)', '温度']);   // 温度は S08-T03
  await select.selectOption('stress');
  await expect(select).toHaveValue('stress');
  await select.selectOption('temperature');
  await expect(select).toHaveValue('temperature');
  await select.selectOption('');
  await expect(select).toHaveValue('');
});
