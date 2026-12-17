import { expect, test } from '@playwright/test';

test('シーンの設定で物理定数を変え、適用・元に戻す・既定値に戻すができる', async ({ page }) => {
  // 一時停止中の編集は確認が出る (前のテストの状態による) ので承諾する
  page.on('dialog', (d) => d.accept());
  await page.goto('/');
  await expect(page.getByTestId('connection')).toHaveText('接続済み');
  const menu = page.locator('details.menu').filter({ hasText: 'ファイル' });
  const open = async () => {
    await menu.locator('summary').click();
    await menu.getByRole('button', { name: 'シーンの設定…' }).click();
  };

  await open();
  const c = page.getByLabel('光速 c [m/s]');
  await expect(c).toHaveValue('299792458');
  await c.fill('1000');
  await expect(page.getByTestId('constants')).toContainText('変更あり');
  await page.getByRole('button', { name: '適用' }).click();

  await open();
  await expect(page.getByLabel('光速 c [m/s]')).toHaveValue('1000');
  await page.getByLabel('万有引力定数 G [m³/(kg·s²)]').fill('-1');
  await expect(page.getByRole('button', { name: '適用' })).toBeDisabled();
  await page.getByRole('button', { name: '既定値に戻す' }).click();
  await expect(page.getByLabel('光速 c [m/s]')).toHaveValue('299792458');
  await expect(page.getByRole('button', { name: '適用' })).toBeEnabled();
  await page.getByRole('button', { name: 'キャンセル' }).click();

  // 適用は 1 回の編集なので Ctrl+Z で戻る
  await page.keyboard.press('Control+z');
  await open();
  await expect(page.getByLabel('光速 c [m/s]')).toHaveValue('299792458');
});
