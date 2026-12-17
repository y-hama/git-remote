import { expect, test } from '@playwright/test';
import { openSide, sideEntity, sideSend } from './side';

test('V03-5: Hierarchy で作成・名前変更し、Inspector の欄とプリセットの値がバックエンドに届く。削除と元に戻す', async ({ page }) => {
  await page.goto('/');
  await expect.poll(async () => Number(await page.getByTestId('frame-seq').textContent())).toBeGreaterThan(0);
  await openSide(page);
  const hier = page.getByTestId('panel-hierarchy');
  const insp = page.getByTestId('panel-inspector');

  // 作成 → 作ったものが選ばれ、Inspector に欄が出る
  await hier.getByRole('button', { name: '作成' }).click();
  await page.getByRole('menuitem', { name: '球 を作成', exact: true }).click();
  await expect.poll(async () => (await sideEntity(page, '球'))?.components.Shape.kind).toBe('sphere');
  await expect(insp.getByText('物性値')).toBeVisible();
  await expect(insp.getByText('[kg/m³]')).toBeVisible();

  // 名前の変更 (ダブルクリック)
  const id = (await sideEntity(page, '球'))!.id;
  await hier.getByTestId(`entity-${id}`).dblclick();
  await hier.getByLabel('名前の変更').fill('検査球');
  await hier.getByLabel('名前の変更').press('Enter');
  await expect.poll(async () => (await sideEntity(page, '検査球'))?.id).toBe(id);

  // 数値の欄
  await insp.getByLabel('密度').fill('2500');
  await insp.getByLabel('密度').press('Enter');
  await expect.poll(async () => (await sideEntity(page, '検査球'))?.components.PhysicalMaterial.density).toBe(2500);
  await insp.getByLabel('位置 Y').fill('1.25');
  await insp.getByLabel('位置 Y').press('Enter');
  await expect.poll(async () => (await sideEntity(page, '検査球'))?.transform.position[1]).toBe(1.25);

  // プリセット (色も変わる)
  await insp.getByLabel('プリセット').selectOption({ label: '鉄 (鋼)' });
  await expect.poll(async () => (await sideEntity(page, '検査球'))?.components.PhysicalMaterial.density).toBe(7870);
  expect((await sideEntity(page, '検査球'))!.components.Material.baseColor).toEqual([0.56, 0.57, 0.58]);

  if (process.env.ENV3D_SHOT) {
    await page.waitForTimeout(1500);
    await page.screenshot({ path: `${process.env.ENV3D_SHOT}/inspector.png` });
  }

  // Delete で削除、Ctrl+Z で戻る
  await hier.getByTestId(`entity-${id}`).click();
  await page.keyboard.press('Delete');
  await expect.poll(() => sideEntity(page, '検査球')).toBeNull();
  await page.keyboard.press('Control+z');
  await expect.poll(async () => (await sideEntity(page, '検査球'))?.id).toBe(id);

  // 後片付け
  await sideSend(page, 'scene.edit', { ops: [{ op: 'remove', entity: id }] });
  await expect.poll(() => sideEntity(page, '検査球')).toBeNull();
});
