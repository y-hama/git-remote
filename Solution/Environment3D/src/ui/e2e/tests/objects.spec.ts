import { expect, test } from '@playwright/test';
import { openSide, sideEntity, sideSend } from './side';

test('S04-T09: 天球・地面は普通の物体として作れ、中身・面の表示・発光・質量を Inspector で扱える', async ({ page }) => {
  await page.goto('/');
  await expect.poll(async () => Number(await page.getByTestId('frame-seq').textContent())).toBeGreaterThan(0);
  await openSide(page);
  await sideSend(page, 'scene.new', {});
  const hier = page.getByTestId('panel-hierarchy');
  const insp = page.getByTestId('panel-inspector');

  // 天球: 無限遠の球の内側が光る
  await hier.getByRole('button', { name: '作成' }).click();
  await page.getByRole('menuitem', { name: '天球 を作成' }).click();
  await expect.poll(async () => (await sideEntity(page, '天球'))?.components.Shape?.atInfinity).toBe(true);
  const sky = await sideEntity(page, '天球');
  expect(sky?.components.Emission?.side).toBe('back');
  expect(sky?.components.Emission?.pattern).toBe('stars');
  const em = insp.getByTestId('component-Emission');
  await expect(em).toBeVisible();
  await em.getByLabel('模様').selectOption({ label: '一様' });
  await expect.poll(async () => (await sideEntity(page, '天球'))?.components.Emission?.pattern).toBe('uniform');

  // 球: 中身を殻にすると質量の計算値が変わる
  await hier.getByRole('button', { name: '作成' }).click();
  await page.getByRole('menuitem', { name: '球 を作成', exact: true }).click();
  await expect.poll(async () => (await sideEntity(page, '球'))?.components.Shape?.kind).toBe('sphere');
  const shape = insp.getByTestId('component-Shape');
  const mass = insp.getByTestId('mass-readout');
  await expect(mass).toContainText('質量 (計算値): 523.6 kg');   // 半径 0.5 m、密度 1000
  await shape.getByLabel('中身').selectOption({ label: '殻 (中空)' });
  await expect.poll(async () => (await sideEntity(page, '球'))?.components.Shape?.interior).toBe('shell');
  await expect(mass).toContainText('質量 (計算値): 30.79 kg');   // 厚さ 0.01 m
  await expect(insp.getByTestId('component-Material').getByLabel('面の表示')).toHaveValue('auto');

  // 発光を足す
  await insp.getByLabel('コンポーネントを追加…').selectOption({ label: '発光' });
  await expect.poll(async () => (await sideEntity(page, '球'))?.components.Emission?.radiance).toBe(100);

  // 地面: 固定した大きな箱
  await hier.getByRole('button', { name: '作成' }).click();
  await page.getByRole('menuitem', { name: '地面 を作成' }).click();
  await expect.poll(async () => (await sideEntity(page, '地面'))?.components.PhysicalMaterial?.fixed).toBe(true);
  expect((await sideEntity(page, '地面'))?.components.Shape?.kind).toBe('box');
});
