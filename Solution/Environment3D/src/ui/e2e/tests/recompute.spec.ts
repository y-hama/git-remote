import { expect, test } from '@playwright/test';
import { openSide, sideSend } from './side';

test('S06-T08: 一時停止中に精密再計算し、差を表示して、結果と元の状態を切り替えられる', async ({ page }) => {
  page.on('dialog', (d) => d.accept());
  page.on('pageerror', (e) => console.log('PAGEERROR', e.message));
  await page.goto('/');
  await expect.poll(async () => Number(await page.getByTestId('frame-seq').textContent())).toBeGreaterThan(0);
  await openSide(page);
  const menu = page.locator('details.menu').filter({ hasText: 'ファイル' });
  await menu.locator('summary').click();
  await menu.getByRole('button', { name: /開く/ }).click();
  await page.getByTestId('file-list').getByRole('button', { name: /落下と衝突/ }).click();
  await expect(page).toHaveTitle(/^落下と衝突/);

  // 準備完了では始められない。コマ送りで一時停止にする
  await menu.locator('summary').click();
  await menu.getByRole('button', { name: '精密再計算…' }).click();
  const dlg = page.getByRole('dialog', { name: '精密再計算' });
  await expect(dlg.getByRole('button', { name: '開始' })).toBeDisabled();
  await dlg.getByRole('button', { name: '閉じる' }).click();
  for (let i = 0; i < 5; i++) await page.getByRole('button', { name: 'コマ送り' }).click();

  await menu.locator('summary').click();
  await menu.getByRole('button', { name: '精密再計算…' }).click();
  await expect(dlg.getByTestId('recompute-estimate')).toContainText('所要時間の見込み');
  await dlg.getByLabel('時間刻み').selectOption('2');
  await dlg.getByRole('button', { name: '開始' }).click();
  await expect(dlg.getByTestId('recompute-result')).toContainText('刻み 1/2', { timeout: 60_000 });
  await expect(dlg.getByTestId('recompute-result')).toContainText('位置の差の最大');

  await dlg.getByRole('button', { name: '結果を表示' }).click();
  await expect(dlg.getByRole('button', { name: '元の状態に戻す' })).toBeVisible();
  await expect(dlg.getByRole('button', { name: '開始' })).toBeDisabled();
  await dlg.getByRole('button', { name: '元の状態に戻す' }).click();
  await expect(dlg.getByRole('button', { name: '結果を表示' })).toBeVisible();
  // 後のテストのために軽いシーンに戻す (CPU の描画が遅くならないように)
  await sideSend(page, 'scene.new', {});
});
