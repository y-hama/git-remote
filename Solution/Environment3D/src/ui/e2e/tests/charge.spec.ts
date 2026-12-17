import { expect, test } from '@playwright/test';
import { openSide, sideEntity, sideSend } from './side';

test('S07-T01: Inspector で電荷と荷電粒子群を付けて設定できる', async ({ page }) => {
  page.on('dialog', (d) => d.accept());
  await page.goto('/');
  await expect.poll(async () => Number(await page.getByTestId('frame-seq').textContent())).toBeGreaterThan(0);
  await openSide(page);
  const hier = page.getByTestId('panel-hierarchy');
  const insp = page.getByTestId('panel-inspector');

  await hier.getByRole('button', { name: '作成' }).click();
  await page.getByRole('menuitem', { name: '球 を作成', exact: true }).click();
  await expect.poll(async () => (await sideEntity(page, '球'))?.components.Shape.kind).toBe('sphere');
  const id = (await sideEntity(page, '球'))!.id;

  // 電荷
  await insp.getByLabel(/コンポーネントを追加/).selectOption({ label: '電荷' });
  await expect.poll(async () => (await sideEntity(page, '球'))?.components.Charge?.unit).toBe('C');
  await insp.getByLabel('単位', { exact: true }).selectOption('e');
  await insp.getByLabel('電荷', { exact: true }).fill('3');
  await insp.getByLabel('電荷', { exact: true }).press('Enter');
  await expect.poll(async () => (await sideEntity(page, '球'))?.components.Charge?.value).toBe(3);
  expect((await sideEntity(page, '球'))!.components.Charge.unit).toBe('e');

  // 荷電粒子群
  await insp.getByLabel(/コンポーネントを追加/).selectOption({ label: '荷電粒子群' });
  await expect.poll(async () => (await sideEntity(page, '球'))?.components.ParticleSet?.species).toBe('electron');
  await insp.getByLabel('粒子の数').fill('200');
  await insp.getByLabel('粒子の数').press('Enter');
  await expect.poll(async () => (await sideEntity(page, '球'))?.components.ParticleSet?.count).toBe(200);
  await insp.getByLabel('種類', { exact: true }).last().selectOption('proton');
  await expect.poll(async () => (await sideEntity(page, '球'))?.components.ParticleSet?.species).toBe('proton');

  await sideSend(page, 'scene.edit', { ops: [{ op: 'remove', entity: id }] });
  await expect.poll(() => sideEntity(page, '球')).toBeNull();
});
