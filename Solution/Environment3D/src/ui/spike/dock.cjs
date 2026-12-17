// S12-T01 スパイク: dockview のパネルに Razor コンポーネント (カスタム要素) を載せられるか
const { chromium } = require('playwright');
const port = process.env.SPIKE_PORT ?? '5190';
(async () => {
  const browser = await chromium.launch();
  const page = await browser.newPage({ viewport: { width: 1400, height: 800 } });
  page.on('pageerror', (e) => console.log('pageerror:', String(e).slice(0, 200)));
  page.on('console', (m) => { if (m.type() === 'error') console.log('console.error:', m.text().slice(0, 200)); });
  await page.goto(`http://127.0.0.1:${port}/dock.html`);
  const panel = (n) => page.getByTestId(`panel-${n}`);
  const names = ['Scene', 'Hierarchy', 'Inspector', 'Console'];
  const ok = {};
  try {
    for (const n of names) await panel(n).waitFor({ timeout: 15000 });
    ok.render = true;
  } catch { ok.render = false; }
  console.log('1. 4 つのパネルに Razor コンポーネントが描画される:', ok.render);
  if (!ok.render) { console.log(await page.content().then(c => c.slice(0, 1500))); await browser.close(); return; }
  // 2. Blazor のイベントが効く (ボタンと入力)
  for (let i = 0; i < 3; i++) await page.getByTestId('count-Inspector').click();
  await page.getByTestId('text-Inspector').fill('abc');
  console.log('2. ボタン 3 回と入力が反映:', await page.getByTestId('count-Inspector').textContent(), '/', await page.getByTestId('echo-Inspector').textContent());
  // 3. タブをドラッグして別の位置へ (Inspector のタブを Scene のグループの下側へドロップ)。HTML5 のドラッグ&ドロップなので dragTo を使う
  await page.evaluate(() => {
    window.__removed = 0; window.__added = 0;
    new MutationObserver((ms) => { for (const m of ms) { m.removedNodes.forEach((n) => { if (n.tagName === 'E3D-PANEL' || n.querySelector?.('e3d-panel')) window.__removed++; }); m.addedNodes.forEach((n) => { if (n.tagName === 'E3D-PANEL' || n.querySelector?.('e3d-panel')) window.__added++; }); } }).observe(document.body, { childList: true, subtree: true });
  });
  const groupsBefore = await page.evaluate(() => window.dockApi.groups.length);
  const sceneGroup = page.locator('.dv-groupview', { has: page.locator('.dv-tab', { hasText: 'Scene' }) });
  const sb = await sceneGroup.boundingBox();
  await page.locator('.dv-tab', { hasText: 'Inspector' }).dragTo(sceneGroup, { targetPosition: { x: sb.width / 2, y: sb.height * 0.9 } });
  await page.waitForTimeout(1000);
  const groupsAfter = await page.evaluate(() => window.dockApi.groups.length);
  const insp = await page.evaluate(() => { const p = window.dockApi.getPanel('insp'); return p?.group?.id + ' / Scene group ' + window.dockApi.getPanel('scene')?.group?.id; });
  console.log('3. ドラッグ: グループ数', groupsBefore, '→', groupsAfter, '| Inspector のグループ / Scene のグループ:', insp);
  const stats = await page.evaluate(() => ({ removed: window.__removed, added: window.__added }));
  console.log('   e3d-panel の DOM からの取り外し/追加:', stats.removed, '/', stats.added);
  const afterCount = await page.getByTestId('count-Inspector').textContent().catch(() => null);
  const afterEcho = await page.getByTestId('echo-Inspector').textContent().catch(() => null);
  console.log('   移動後の状態 (保たれていれば count 3 / abc):', afterCount, '/', afterEcho);
  if (afterCount) { await page.getByTestId('count-Inspector').click(); await page.waitForTimeout(300); console.log('   移動後にクリックして:', await page.getByTestId('count-Inspector').textContent()); }
  // 3b. Inspector を Console のグループへ重ねてタブにし、タブの切り替えを往復する (非表示のタブの内容は DOM から外れることがある)
  const consGroup = page.locator('.dv-groupview', { has: page.locator('.dv-tab', { hasText: 'Console' }) });
  const cb = await consGroup.boundingBox();
  await page.locator('.dv-tab', { hasText: 'Inspector' }).dragTo(consGroup, { targetPosition: { x: cb.width / 2, y: cb.height / 2 } });
  await page.waitForTimeout(800);
  const sameGroup = await page.evaluate(() => window.dockApi.getPanel('insp').group.id === window.dockApi.getPanel('cons').group.id);
  console.log('3b. Inspector が Console と同じグループ (タブ) になった:', sameGroup);
  const rm0 = await page.evaluate(() => window.__removed);
  for (let i = 0; i < 3; i++) {
    await page.locator('.dv-tab', { hasText: 'Console' }).click(); await page.waitForTimeout(200);
    await page.locator('.dv-tab', { hasText: 'Inspector' }).click(); await page.waitForTimeout(300);
  }
  const rm1 = await page.evaluate(() => window.__removed);
  console.log('   タブ切り替え 3 往復での e3d-panel の取り外し回数:', rm1 - rm0, '| 状態:', await page.getByTestId('count-Inspector').textContent().catch(() => '(DOMに無い)'), '/', await page.getByTestId('echo-Inspector').textContent().catch(() => '(DOMに無い)'));
  // 3c. フローティング表示
  await page.evaluate(() => window.dockApi.addFloatingGroup(window.dockApi.getPanel('insp'), { position: { left: 100, top: 100 }, width: 300, height: 200 }));
  await page.waitForTimeout(800);
  console.log('3c. フローティングにした後の状態:', await page.getByTestId('count-Inspector').textContent().catch(() => '(DOMに無い)'), '/', await page.getByTestId('echo-Inspector').textContent().catch(() => '(DOMに無い)'));
  // 4. レイアウトの保存と復元
  const json = await page.evaluate(() => window.dockApi.toJSON());
  await page.evaluate((j) => { window.dockApi.clear(); window.dockApi.fromJSON(j); }, json);
  await page.waitForTimeout(1500);
  const restored = await Promise.all(names.map((n) => panel(n).count()));
  console.log('4. toJSON → clear → fromJSON 後に 4 パネルが復元:', restored.join(','));
  await browser.close();
})().catch((e) => { console.error(e); process.exit(1); });
