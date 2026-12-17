// 長く非表示のタブで Razor コンポーネントの状態が保たれるか
const { chromium } = require('playwright');
(async () => {
  const b = await chromium.launch(); const page = await b.newPage({ viewport: { width: 1400, height: 800 } });
  await page.goto(`http://127.0.0.1:${process.env.SPIKE_PORT ?? 5190}/dock.html${process.env.DOCK_QUERY ?? ''}`);
  await page.getByTestId('panel-Inspector').waitFor({ timeout: 15000 });
  for (let i = 0; i < 2; i++) await page.getByTestId('count-Inspector').click();
  await page.getByTestId('text-Inspector').fill('keep');
  const consGroup = page.locator('.dv-groupview', { has: page.locator('.dv-tab', { hasText: 'Console' }) });
  const cb = await consGroup.boundingBox();
  await page.locator('.dv-tab', { hasText: 'Inspector' }).dragTo(consGroup, { force: true, targetPosition: { x: cb.width / 2, y: cb.height / 2 } });
  await page.waitForTimeout(500);
  await page.locator('.dv-tab', { hasText: 'Console' }).click();
  console.log('Inspector が非表示の間 DOM にあるか:', await page.getByTestId('panel-Inspector').count());
  for (const sec of [5, 20]) {
    await page.waitForTimeout(sec * 1000 - (sec === 20 ? 5000 : 0));
    await page.locator('.dv-tab', { hasText: 'Inspector' }).click(); await page.waitForTimeout(300);
    console.log(`非表示から約 ${sec} 秒後に戻した状態:`, await page.getByTestId('count-Inspector').textContent().catch(() => '(無い)'), '/', await page.getByTestId('echo-Inspector').textContent().catch(() => '(無い)'));
    await page.locator('.dv-tab', { hasText: 'Console' }).click();
  }
  await b.close();
})().catch((e) => { console.error(e); process.exit(1); });
