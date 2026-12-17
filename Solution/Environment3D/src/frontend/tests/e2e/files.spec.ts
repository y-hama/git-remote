import { expect, test } from '@playwright/test';
import { openSide, sideEntity } from './side';

test('V03-4: サンプルを開き、編集して名前を付けて保存し、新規から開き直すと同じ内容。未保存なら確認する', async ({ page }) => {
  page.on('pageerror', (e) => console.log('PAGEERROR', e.message));
  await page.goto('/');
  await expect.poll(async () => Number(await page.getByTestId('frame-seq').textContent())).toBeGreaterThan(0);
  await openSide(page);
  const menu = page.locator('details.menu').filter({ hasText: 'ファイル' });

  // 開く (一覧から「形状の一覧」)
  await menu.locator('summary').click();
  await menu.getByRole('button', { name: /開く/ }).click();
  await page.getByTestId('file-list').getByRole('button', { name: /形状の一覧/ }).click();
  await expect.poll(async () => (await sideEntity(page, 'カプセル'))?.components.Shape.kind).toBe('capsule');
  await expect(page.getByTestId('panel-hierarchy').getByText('四面体 (メッシュ)')).toBeVisible();
  await expect(page).toHaveTitle(/^形状の一覧 — Environment3D/);
  if (process.env.ENV3D_SHOT) {
    await page.waitForTimeout(1500);
    await page.screenshot({ path: `${process.env.ENV3D_SHOT}/shapes.png` });
  }

  // 編集すると題名に * が付く
  const hier = page.getByTestId('panel-hierarchy');
  const id = (await sideEntity(page, '球'))!.id;
  await hier.getByTestId(`entity-${id}`).dblclick();
  await hier.getByLabel('名前の変更').fill('保存した球');
  await hier.getByLabel('名前の変更').press('Enter');
  await expect(page).toHaveTitle(/^形状の一覧 \* — /);

  // 名前を付けて保存 (Ctrl+Shift+S)
  await page.getByTestId('scene-view').click({ position: { x: 5, y: 5 } });
  await page.keyboard.press('Control+Shift+S');
  await page.getByLabel('ファイル名').fill('e2e/保存テスト');
  await page.getByRole('dialog').getByRole('button', { name: '保存' }).click();
  await expect(page).toHaveTitle(/^保存テスト — /);

  // 新規 → 空になる
  await menu.locator('summary').click();
  await menu.getByRole('button', { name: '新規' }).click();
  await expect.poll(() => sideEntity(page, '保存した球')).toBeNull();
  await expect(page).toHaveTitle(/^新しいシーン — /);

  // 最近使ったファイルから開き直す
  await menu.locator('summary').click();
  await menu.getByRole('button', { name: '保存テスト' }).click();
  await expect.poll(async () => (await sideEntity(page, '保存した球'))?.id).toBe(id);
  expect((await sideEntity(page, '四面体 (メッシュ)'))!.components.Shape.meshPath).toBe('assets/tetra.obj');

  // 未保存の変更があると確認が出る (キャンセルすれば開かない)
  await hier.getByTestId(`entity-${id}`).click();
  await page.keyboard.press('Delete');
  await expect.poll(() => sideEntity(page, '保存した球')).toBeNull();
  let asked = '';
  page.once('dialog', async (d) => {
    asked = d.message();
    await d.dismiss();
  });
  await menu.locator('summary').click();
  await menu.getByRole('button', { name: '新規' }).click();
  expect(asked).toContain('保存していない変更');
  expect(await sideEntity(page, '台')).not.toBeNull();

  // 後片付け: 他のテストのために新規へ
  page.once('dialog', (d) => d.accept());
  await menu.locator('summary').click();
  await menu.getByRole('button', { name: '新規' }).click();
  await expect.poll(() => sideEntity(page, '台')).toBeNull();
});
