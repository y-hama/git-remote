// S12-T01 スパイクの計測: Blazor Server の SVG オーバーレイの往復遅延と、画像経路の表示 fps
// 使い方: SPIKE_PORT=5190 node measure.cjs   (ホストを先に起動しておく)
const { chromium } = require('playwright');
const port = process.env.SPIKE_PORT ?? '5190';
const pct = (a, p) => { const s = [...a].sort((x, y) => x - y); return s.length ? s[Math.min(s.length - 1, Math.floor(s.length * p))] : NaN; };
async function run(browser, label, query, seconds) {
  const page = await browser.newPage({ viewport: { width: 1300, height: 740 } });
  const errors = [];
  page.on('pageerror', (e) => errors.push(String(e)));
  await page.goto(`http://127.0.0.1:${port}/${query}`);
  await page.waitForFunction(() => window.e3dStats?.ready === true, null, { timeout: 30000 });
  const box = await page.getByTestId('scene-view').boundingBox();
  const cx = box.x + 640, cy = box.y + 360;
  await page.mouse.move(cx, cy);
  await page.mouse.down();
  const t0 = Date.now(); let n = 0;
  const imgBefore = await page.evaluate(() => ({ ...window.imageLayerStats }));
  while (Date.now() - t0 < seconds * 1000) {           // 約 120Hz で円を描くように動かす
    n++;
    await page.mouse.move(cx + Math.cos(n / 15) * 200, cy + Math.sin(n / 15) * 150);
    await page.waitForTimeout(8);
  }
  await page.mouse.up();
  await page.waitForTimeout(500);
  const r = await page.evaluate(() => ({ stats: { sent: window.e3dStats.sent, applied: window.e3dStats.applied, lat: window.e3dStats.latencies }, img: { ...window.imageLayerStats },
    elements: Number(document.querySelector('[data-testid=overlay-layer]').getAttribute('data-elements')) }));
  await page.close();
  const dt = (Date.now() - t0) / 1000;
  const lat = r.stats.lat;
  console.log(`\n[${label}] ${seconds}s  オーバーレイ ${r.elements} 要素`);
  console.log(`  入力: 送信 ${r.stats.sent} / 反映 ${r.stats.applied}  往復遅延 ms: p50=${pct(lat, .5).toFixed(1)} p95=${pct(lat, .95).toFixed(1)} max=${Math.max(...lat).toFixed(1)}`);
  if (r.img.gl !== undefined && r.img.received > 0)
    console.log(`  画像: WebGL2=${r.img.gl} 受信 ${r.img.received} 表示 ${r.img.shown} (${((r.img.shown - imgBefore.shown) / dt).toFixed(1)} fps) 破棄 ${r.img.dropped} 送信→表示の遅延 ${r.img.latencyMs.toFixed(0)} ms`);
  if (errors.length) console.log('  ページのエラー:', errors.slice(0, 3));
}
(async () => {
  const browser = await chromium.launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'] });
  await run(browser, '入力のみ (画像なし)', '?frames=0', 6);
  await run(browser, '入力 + 画像 640x360 (応答で流量制御)', '?w=640&h=360', 8);
  await run(browser, '入力 + 画像 1280x720 (応答で流量制御)', '?w=1280&h=720', 8);
  await browser.close();
})().catch((e) => { console.error(e); process.exit(1); });
