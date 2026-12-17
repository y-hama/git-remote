// 入力の取りまとめ: ポインタの移動を描画フレームに 1 回へまとめて C# を呼ぶ。往復 (送信 → オーバーレイの更新) の遅延を測る
window.e3dStats = { sent: 0, applied: 0, latencies: [], ready: false };
window.e3dInput = {
  start(ref, viewId, overlayId) {
    const view = document.getElementById(viewId), overlay = document.getElementById(overlayId);
    const st = window.e3dStats, sentAt = new Map();
    let ox = 0, oy = 0, dirty = false, dragging = false, seq = 0;
    new MutationObserver(() => {
      const s = Number(overlay.getAttribute('data-seq'));
      const t = sentAt.get(s);
      if (t !== undefined) { st.latencies.push(performance.now() - t); st.applied++; sentAt.delete(s); }
    }).observe(overlay, { attributes: true, attributeFilter: ['data-seq'] });
    view.addEventListener('pointerdown', (e) => { dragging = true; view.setPointerCapture(e.pointerId); ox = e.clientX; oy = e.clientY; });
    view.addEventListener('pointerup', () => { dragging = false; });
    view.addEventListener('pointermove', (e) => { if (dragging) { ox = e.clientX; oy = e.clientY; dirty = true; } });
    const tick = () => {
      if (dirty) {
        dirty = false; seq++;
        sentAt.set(seq, performance.now()); st.sent++;
        ref.invokeMethodAsync('OnPointer', ox, oy, seq);
      }
      requestAnimationFrame(tick);
    };
    requestAnimationFrame(tick);
    st.ready = true;
  },
};
