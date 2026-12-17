// 実機確認用の数値表示 (右上)。画像の fps・遅延と、入力の往復遅延 (直近 200 件)
(function () {
  const d = document.createElement('div');
  d.id = 'hud'; d.setAttribute('data-testid', 'hud');
  d.style.cssText = 'position:fixed;right:8px;top:8px;background:#000a;color:#0f0;font:12px monospace;padding:6px;z-index:99999;white-space:pre';
  document.addEventListener('DOMContentLoaded', () => document.body.appendChild(d));
  let last = { shown: 0, t: performance.now() };
  setInterval(() => {
    const i = window.imageLayerStats || {}, e = window.e3dStats || { latencies: [] };
    const now = performance.now();
    const fps = ((i.shown || 0) - last.shown) * 1000 / (now - last.t);
    last = { shown: i.shown || 0, t: now };
    const l = e.latencies.slice(-200).sort((a, b) => a - b);
    const p = (q) => (l.length ? l[Math.floor(l.length * q)].toFixed(1) : '-');
    d.textContent = `画像 ${fps.toFixed(1)} fps  送信→表示 ${(i.latencyMs || 0).toFixed(0)} ms  破棄 ${i.dropped || 0}  WebGL2=${i.gl}\n入力 往復 p50 ${p(0.5)} / p95 ${p(0.95)} ms  (${l.length} 件)`;
  }, 1000);
})();
