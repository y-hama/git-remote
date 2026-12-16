import { expect, test, type Page } from '@playwright/test';

/** もう 1 つの接続 (テスト用) でシーンを編集し、届いた scene.state を覚える。 */
async function openSide(page: Page) {
  await page.evaluate(
    () =>
      new Promise<void>((resolve) => {
        const ws = new WebSocket(`ws://${location.host}/ws`);
        const w = window as unknown as { side: WebSocket; sideScene: unknown };
        w.side = ws;
        ws.onmessage = (m) => {
          if (typeof m.data !== 'string') return;
          const env = JSON.parse(m.data);
          if (env.type === 'scene.state') w.sideScene = env.payload.scene;
        };
        ws.onopen = () => {
          ws.send(JSON.stringify({ v: 1, type: 'session.hello', id: 's0', payload: { clientVersion: 'e2e', preferredTransport: 'webSocket' } }));
          resolve();
        };
      }),
  );
}

const sideSend = (page: Page, type: string, payload: unknown) =>
  page.evaluate(([t, p]) => (window as unknown as { side: WebSocket }).side.send(JSON.stringify({ v: 1, type: t, id: 'side', payload: p })), [type, payload] as const);

const entityX = (page: Page, name: string) =>
  page.evaluate((n) => {
    const s = (window as unknown as { sideScene?: { entities: { name: string; transform: { position: number[] } }[] } }).sideScene;
    return s?.entities.find((e) => e.name === n)?.transform.position[0] ?? null;
  }, name);

test('クリックで選び、ギズモの X 軸をドラッグして移動し、元に戻せる (V03-2 の画面操作)', async ({ page }) => {
  // 前のテストで動いたカメラを既定 (0,2,8 から原点を見る) に戻してから読み込み直す
  await page.goto('/');
  await openSide(page);
  const pitch = -Math.atan2(2, 8);
  await sideSend(page, 'camera.set', { position: [0, 2, 8], rotation: [Math.sin(pitch / 2), 0, 0, Math.cos(pitch / 2)], fovYDeg: 50, pivotDistance: Math.hypot(2, 8) });
  await page.waitForTimeout(200);
  await page.reload();
  await expect.poll(async () => Number(await page.getByTestId('frame-seq').textContent())).toBeGreaterThan(0);
  await openSide(page);
  await sideSend(page, 'scene.edit', { ops: [{ op: 'add', value: { name: 'e2e箱', components: { Shape: { kind: 'box' } } } }] });
  await expect.poll(() => entityX(page, 'e2e箱')).toBe(0);

  const overlay = page.getByTestId('overlay-layer');
  const box = (await overlay.boundingBox())!;
  const selection = page.getByTestId('selection');

  // 空をクリック → 選択解除、中央 (原点の箱) をクリック → 選択
  await page.mouse.click(box.x + 20, box.y + 40);
  await expect(selection).toHaveAttribute('data-ids', '');
  await page.mouse.click(box.x + box.width / 2, box.y + box.height / 2);
  await expect(selection).not.toHaveAttribute('data-ids', '');

  // X 軸の取っ手をつかんで右へ
  await expect.poll(async () => (await overlay.getAttribute('data-x-handle')) ?? '').not.toBe('');
  // 目視確認用 (環境変数 ENV3D_SHOT にフォルダを指定したとき)
  if (process.env.ENV3D_SHOT) {
    await page.waitForTimeout(300);
    await page.getByTestId('scene-view').screenshot({ path: `${process.env.ENV3D_SHOT}/gizmo.png` });
  }
  const [u, v] = (await overlay.getAttribute('data-x-handle'))!.split(',').map(Number);
  const hx = box.x + u * box.width, hy = box.y + v * box.height;
  await page.mouse.move(hx, hy);
  await page.mouse.down();
  await page.mouse.move(hx + 120, hy, { steps: 8 });
  await page.mouse.up();
  await expect.poll(() => entityX(page, 'e2e箱')).toBeGreaterThan(0.3);
  // Y と Z は変わらない (軸に沿った移動)
  const pos = await page.evaluate(() => (window as unknown as { sideScene: { entities: { name: string; transform: { position: number[] } }[] } }).sideScene.entities.find((e) => e.name === 'e2e箱')!.transform.position);
  expect(pos[1]).toBe(0);
  expect(pos[2]).toBe(0);

  // Ctrl+Z で元に戻る
  await page.getByTestId('scene-view').focus();
  await page.keyboard.press('Control+z');
  await expect.poll(() => entityX(page, 'e2e箱')).toBe(0);

  // 後片付け (他のテストの画像に影響しないように)
  const id = await page.evaluate(() => (window as unknown as { sideScene: { entities: { id: number; name: string }[] } }).sideScene.entities.find((e) => e.name === 'e2e箱')!.id);
  await sideSend(page, 'scene.edit', { ops: [{ op: 'remove', entity: id }] });
  await expect.poll(() => entityX(page, 'e2e箱')).toBeNull();
});
