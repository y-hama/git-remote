const { chromium } = require('playwright');
(async () => {
  const b = await chromium.launch(); const page = await b.newPage({ viewport: { width: 1400, height: 800 } });
  page.on('console', (m) => { if (['error', 'warning'].includes(m.type())) console.log('console.' + m.type() + ':', m.text().slice(0, 160)); });
  await page.goto(`http://127.0.0.1:${process.env.SPIKE_PORT ?? 5190}/dock.html${process.env.DOCK_QUERY ?? ''}`);
  await page.getByTestId('panel-Inspector').waitFor({ timeout: 15000 });
  await page.getByTestId('count-Inspector').click();
  const consGroup = page.locator('.dv-groupview', { has: page.locator('.dv-tab', { hasText: 'Console' }) });
  const cb = await consGroup.boundingBox();
  await page.locator('.dv-tab', { hasText: 'Inspector' }).dragTo(consGroup, { force: true, targetPosition: { x: cb.width / 2, y: cb.height / 2 } });
  await page.waitForTimeout(500);
  await page.locator('.dv-tab', { hasText: 'Console' }).click();
  const snap = (label) => page.evaluate((l) => {
    const els = [...document.querySelectorAll('e3d-panel')].map((e) => `${e.getAttribute('name')}:${e.isConnected ? 'conn' : 'disc'}:${e.innerHTML.length}`);
    return l + ' → ' + els.join(' | ') + ' | circuits? ' + (typeof Blazor !== 'undefined');
  }, label);
  console.log(await snap('非表示直後'));
  await page.waitForTimeout(3000); console.log(await snap('3 秒後'));
  await page.waitForTimeout(4000); console.log(await snap('7 秒後'));
  await page.locator('.dv-tab', { hasText: 'Inspector' }).click(); await page.waitForTimeout(500);
  console.log(await snap('戻した直後'));
  await page.waitForTimeout(1500); console.log(await snap('戻して 2 秒後'));
  await b.close();
})().catch((e) => { console.error(e); process.exit(1); });
