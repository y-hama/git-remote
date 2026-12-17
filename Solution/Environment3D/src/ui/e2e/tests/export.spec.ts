import { expect, test } from '@playwright/test';
import { openSide, sideSend } from './side';

test('S04-T06: 一時停止中だけ高解像度出力でき、進捗・中止・保存先が表示される', async ({ page }) => {
  await page.goto('/');
  await expect.poll(async () => Number(await page.getByTestId('frame-seq').textContent())).toBeGreaterThan(0);
  await openSide(page);
  await sideSend(page, 'scene.new', {});
  const btn = page.getByRole('button', { name: '高解像度出力' });
  await expect(btn).toBeDisabled(); // Ready では使えない
  await page.getByRole('button', { name: 'コマ送り' }).click();
  await expect(btn).toBeEnabled();
  await btn.click();
  const dlg = page.getByRole('dialog', { name: '高解像度出力' });
  await expect(dlg.getByLabel('大きさ')).toContainText('1920×');

  // 重い設定で始めて中止
  await dlg.getByLabel('画素あたりの光線数').fill('65536');
  await dlg.getByRole('button', { name: '出力' }).click();
  await expect(dlg.getByTestId('export-status')).toHaveAttribute('data-state', 'running');
  await expect(dlg.getByLabel('進み具合')).toBeVisible();
  await dlg.getByRole('button', { name: '中止' }).click();
  await expect(dlg.getByTestId('export-status')).toHaveAttribute('data-state', 'cancelled');

  // 軽い設定で最後まで
  await dlg.getByLabel('画素あたりの光線数').fill('1');
  await dlg.getByLabel('最大反射回数').fill('1');
  await dlg.getByRole('button', { name: '出力' }).click();
  await expect(dlg.getByTestId('export-status')).toHaveAttribute('data-state', 'done', { timeout: 60_000 });
  await expect(dlg.getByTestId('export-path')).toContainText('.png');
  await dlg.getByRole('button', { name: '閉じる' }).click();
  await expect(dlg).toHaveCount(0);
});
