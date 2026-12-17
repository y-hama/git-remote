import { expect, test } from '@playwright/test';
import { openSide, sideSend } from './side';

test('S04-T07: 連番画像 (高画質は一時停止中のみ・指定枚数で終わる / 実時間は止めるまで)', async ({ page }) => {
  await page.goto('/');
  await expect.poll(async () => Number(await page.getByTestId('frame-seq').textContent())).toBeGreaterThan(0);
  await openSide(page);
  await sideSend(page, 'scene.new', {});
  await page.getByRole('button', { name: '連番画像' }).click();
  const dlg = page.getByRole('dialog', { name: '連番画像' });

  // 高画質: Ready では始められない
  await dlg.getByLabel('種類').selectOption('offline');
  await dlg.getByLabel('枚数 (0 は止めるまで)').fill('2');
  await expect(dlg.getByRole('button', { name: '開始' })).toBeDisabled();
  await dlg.getByRole('button', { name: '閉じる' }).click();
  await page.getByRole('button', { name: 'コマ送り' }).click();
  await page.getByRole('button', { name: '連番画像' }).click();
  await dlg.getByLabel('種類').selectOption('offline');
  await dlg.getByLabel('枚数 (0 は止めるまで)').fill('2');
  await dlg.getByLabel('画素あたりの光線数').fill('1');
  await dlg.getByRole('button', { name: '開始' }).click();
  await expect(dlg.getByTestId('sequence-status')).toHaveAttribute('data-state', 'done', { timeout: 60_000 });
  await expect(dlg.getByTestId('sequence-status')).toContainText('2 枚保存');

  // 実時間: 始めて止める
  await dlg.getByLabel('種類').selectOption('realtime');
  await dlg.getByLabel('枚数 (0 は止めるまで)').fill('0');
  await dlg.getByRole('button', { name: '開始' }).click();
  await expect(dlg.getByTestId('sequence-status')).toHaveAttribute('data-state', 'running');
  await dlg.getByRole('button', { name: '停止' }).click();
  await expect(dlg.getByTestId('sequence-status')).toHaveAttribute('data-state', 'stopped');
  await expect(dlg.getByTestId('sequence-folder')).toContainText('realtime');
});
