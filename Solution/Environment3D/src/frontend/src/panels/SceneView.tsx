import { useEffect, useRef, useState } from 'react';
import { t } from '../i18n';
import { useFrameSource } from '../net/frameSource';
import type { Frame } from '../net/frame';
import { useFrameStore } from '../store/frameStore';
import { useSimStore } from '../store/simStore';
import { ImageLayer } from '../viewport/ImageLayer';
import { CameraController } from '../viewport/CameraController';
import { useActions } from '../actions';
import { ResolutionController } from '../viewport/ResolutionController';
import { useRenderStore } from '../store/renderStore';
import { useSceneStore } from '../store/sceneStore';
import { GizmoOverlay } from '../viewport/GizmoOverlay';
import type { GizmoMode, GizmoSpace } from '../viewport/gizmoMath';
import { rotation } from '../viewport/camera';

/** Scene ビュー: バックエンドの画像 (WebGL2) と左上の統計。カメラ操作は S02-T06 で追加する。 */
export function SceneView() {
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const rootRef = useRef<HTMLDivElement>(null);
  const controllerRef = useRef<CameraController | null>(null);
  const actions = useActions();
  const serverCamera = useSimStore((s) => s.serverCamera);
  const resolutionRef = useRef<ResolutionController | null>(null);
  const mode = useRenderStore((s) => s.mode);
  const autoReducedTo = useRenderStore((s) => s.autoReducedTo);
  const connection = useSimStore((s) => s.connection);
  const transport = useSimStore((s) => s.transport);
  const source = useFrameSource();
  const status = useSimStore((s) => s.status);
  const welcome = useSimStore((s) => s.welcome);
  const lastError = useSimStore((s) => s.lastError);
  const frame = useFrameStore();
  const [glError, setGlError] = useState<string | null>(null);
  const overlayRef = useRef<HTMLCanvasElement>(null);
  const gizmoRef = useRef<GizmoOverlay | null>(null);
  const sceneDoc = useSceneStore((s) => s.scene);
  const selection = useSceneStore((s) => s.selection);
  const [gizmoMode, setGizmoMode] = useState<GizmoMode>('translate');
  const [gizmoSpace, setGizmoSpace] = useState<GizmoSpace>('world');

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    let layer: ImageLayer;
    try {
      layer = new ImageLayer(canvas);
    } catch (e) {
      setGlError(String(e));
      return;
    }
    // 統計の更新は 0.25 秒ごとに間引く (毎フレーム React を再描画しない)。間引いた最後の 1 枚も必ず反映する
    let lastUpdate = 0;
    let shownAtLast = 0;
    let latest: Frame | null = null;
    let timer: ReturnType<typeof setTimeout> | null = null;
    const flush = () => {
      timer = null;
      const f = latest;
      if (!f) return;
      latest = null;
      const now = performance.now();
      const fps = lastUpdate ? ((layer.shown - shownAtLast) * 1000) / (now - lastUpdate) : 0;
      lastUpdate = now;
      shownAtLast = layer.shown;
      const { width: w, height: h } = f.header;
      useFrameStore.getState().set({
        sequence: f.header.sequence,
        width: w,
        height: h,
        renderMs: f.header.renderMs,
        displayFps: fps,
        latencyMs: layer.latencyMs,
        centerSample: layer.centerSample,
      });
    };
    layer.onShown = (f) => {
      latest = f;
      if (timer) return;
      const wait = Math.max(0, lastUpdate + 250 - performance.now());
      timer = setTimeout(flush, wait);
    };
    const off = source.subscribe((f) => {
      layer.submit(f);
      resolutionRef.current?.reportTiming(f.header.renderMs, useSimStore.getState().status?.physicsFrameMs ?? 0);
    });
    return () => {
      off();
      if (timer) clearTimeout(timer);
      layer.dispose();
    };
  }, [source]);

  useEffect(() => {
    const el = rootRef.current;
    if (!el) return;
    const c = new CameraController(el, (m) => actions.setCamera(m));
    controllerRef.current = c;
    const initial = useSimStore.getState().serverCamera;
    if (initial) c.setFromServer(initial);
    return () => {
      c.dispose();
      controllerRef.current = null;
    };
  }, [actions]);

  useEffect(() => {
    if (serverCamera) controllerRef.current?.setFromServer(serverCamera);
  }, [serverCamera]);

  // 実行中の Shift + 左ドラッグ: 物体を引っ張る (設計 05 §3.4)。選択・ギズモより先に受け取る (停止中の Shift + クリックは追加選択のまま)
  useEffect(() => {
    const el = rootRef.current;
    if (!el) return;
    let dragging = false;
    const send = (phase: 'begin' | 'move' | 'end', e: PointerEvent) => {
      const c = controllerRef.current?.current;
      if (!c) return;
      const r = el.getBoundingClientRect();
      actions.drag({
        phase, position: c.position, rotation: rotation(c), fovYDeg: c.fovYDeg,
        aspect: r.width / Math.max(1, r.height),
        u: (e.clientX - r.left) / Math.max(1, r.width), v: (e.clientY - r.top) / Math.max(1, r.height),
      });
    };
    const down = (e: PointerEvent) => {
      if (e.button !== 0 || !e.shiftKey || useSimStore.getState().status?.status !== 'running') return;
      e.stopPropagation();
      e.preventDefault();
      dragging = true;
      send('begin', e);
    };
    const move = (e: PointerEvent) => dragging && send('move', e);
    const up = (e: PointerEvent) => {
      if (!dragging) return;
      dragging = false;
      send('end', e);
    };
    el.addEventListener('pointerdown', down, true);
    window.addEventListener('pointermove', move);
    window.addEventListener('pointerup', up);
    return () => {
      el.removeEventListener('pointerdown', down, true);
      window.removeEventListener('pointermove', move);
      window.removeEventListener('pointerup', up);
    };
  }, [actions]);

  // 選択とギズモ (three.js の層)
  useEffect(() => {
    const canvas = overlayRef.current;
    if (!canvas) return;
    let g: GizmoOverlay;
    try {
      g = new GizmoOverlay(canvas, () => controllerRef.current?.current ?? null, {
        pick: (u, v, additive) => {
          const c = controllerRef.current?.current;
          if (!c) return;
          actions.pick({
            position: c.position, rotation: rotation(c), fovYDeg: c.fovYDeg,
            aspect: canvas.clientWidth / Math.max(1, canvas.clientHeight), u, v, additive,
          });
        },
        select: (id, additive) => useSceneStore.getState().applyPick(id, additive),
        commit: (id, x, label) => actions.edit([{ op: 'setTransform', entity: id, position: x.position, rotation: x.rotation, scale: x.scale }], label),
      });
    } catch {
      return;   // WebGL が使えない (テスト環境など)
    }
    gizmoRef.current = g;
    const s = useSceneStore.getState();
    g.setScene(s.scene, s.selection);
    return () => {
      g.dispose();
      gizmoRef.current = null;
    };
  }, [actions]);

  useEffect(() => gizmoRef.current?.setScene(sceneDoc, selection), [sceneDoc, selection]);
  useEffect(() => gizmoRef.current?.setMode(gizmoMode), [gizmoMode]);
  useEffect(() => gizmoRef.current?.setSpace(gizmoSpace), [gizmoSpace]);

  // W/E/R でギズモの切替 (Unity 準拠)。右ドラッグの飛行中 (WASD) や入力欄では切り替えない
  useEffect(() => {
    let flying = false;
    const down = (e: PointerEvent) => e.button === 2 && (flying = true);
    const up = () => (flying = false);
    const key = (e: KeyboardEvent) => {
      const el = e.target as HTMLElement | null;
      if (flying || e.ctrlKey || e.altKey || e.metaKey || (el && (el.tagName === 'INPUT' || el.tagName === 'TEXTAREA'))) return;
      const m = ({ w: 'translate', e: 'rotate', r: 'scale' } as const)[e.key.toLowerCase() as 'w' | 'e' | 'r'];
      if (m) setGizmoMode(m);
      else if (e.key.toLowerCase() === 'x') setGizmoSpace((s) => (s === 'world' ? 'local' : 'world'));
    };
    window.addEventListener('pointerdown', down);
    window.addEventListener('pointerup', up);
    window.addEventListener('keydown', key);
    return () => {
      window.removeEventListener('pointerdown', down);
      window.removeEventListener('pointerup', up);
      window.removeEventListener('keydown', key);
    };
  }, []);

  // 描画解像度: 表示領域に追従 (接続し直したら送り直す)
  useEffect(() => {
    const el = rootRef.current;
    if (!el || connection !== 'open' || typeof ResizeObserver === 'undefined') return;
    const r = new ResolutionController(el, (w, h) => actions.setResolution(w, h));
    r.onAutoChanged = (s) => useRenderStore.getState().setAutoReducedTo(s);
    r.setMode(useRenderStore.getState().mode);
    resolutionRef.current = r;
    return () => {
      r.dispose();
      resolutionRef.current = null;
    };
  }, [actions, connection]);

  useEffect(() => resolutionRef.current?.setMode(mode), [mode]);

  return (
    <div className="scene-view" data-testid="scene-view" ref={rootRef} tabIndex={0}>
      <canvas ref={canvasRef} className="image-layer" data-testid="image-layer" />
      <canvas ref={overlayRef} className="image-layer overlay-layer" data-testid="overlay-layer" />
      <div className="gizmo-tools" role="group" aria-label={t('gizmo.tools')}>
        {(['translate', 'rotate', 'scale'] as const).map((m) => (
          <button key={m} aria-pressed={gizmoMode === m} title={t(`gizmo.${m}`)} onClick={() => setGizmoMode(m)}>
            {t(`gizmo.${m}Short`)}
          </button>
        ))}
        <button title={t('gizmo.spaceToggle')} onClick={() => setGizmoSpace((s) => (s === 'world' ? 'local' : 'world'))} data-testid="gizmo-space">
          {t(`gizmo.${gizmoSpace}`)}
        </button>
      </div>
      <QuantityLegend />
      <span hidden data-testid="selection" data-ids={selection.join(',')} />
      <div className="scene-stats">
        <div>
          <span data-testid="sim-status">{status ? t(`status.${status.status}`) : '—'}</span>
          {' / '}
          <span data-testid="display-fps">{frame.displayFps.toFixed(0)}</span> fps / {t('scene.latency')}{' '}
          <span data-testid="latency">{frame.latencyMs.toFixed(1)}</span> ms / {t('scene.resolution')} <span data-testid="frame-size">{frame.width}×{frame.height}</span> /{' '}
          {t('scene.frame')} <span data-testid="frame-seq">{frame.sequence}</span> / {t('scene.transport')}{' '}
          <span data-testid="transport">{t(`transport.${transport}`)}</span>
        </div>
        {status && (
          <div>
            {t('scene.step')} <span data-testid="sim-step">{status.step}</span> / {t('scene.time')} {status.time.toFixed(3)} s /{' '}
            {t('toolbar.timeScale')} {status.effectiveTimeScale.toFixed(2)}x
          </div>
        )}
        {welcome && (
          <div data-testid="device">
            {t('scene.device')}: {welcome.deviceKind} {welcome.deviceName}
          </div>
        )}
        {mode === 'auto' && autoReducedTo !== null && (
          <div className="warn" data-testid="auto-reduced">
            {t('scene.autoReduced', { percent: Math.round(autoReducedTo * 100) })}
          </div>
        )}
        {glError && <div role="alert">{glError}</div>}
        {status?.faultMessage && <div role="alert">{t('error.fault', { message: status.faultMessage })}</div>}
        {lastError && <div role="alert">{t('error.operation', { message: lastError })}</div>}
      </div>
      {frame.centerSample && <span hidden data-testid="frame-center" data-rgb={frame.centerSample.join(',')} />}
    </div>
  );
}

/** 色分け表示の凡例 (0 〜 上限、青 → 赤)。 */
function QuantityLegend() {
  const q = useSimStore((s) => s.quantity);
  if (!q?.current || q.max == null) return null;
  return (
    <div className="quantity-legend" data-testid="quantity-legend">
      <div>{q.displayName}</div>
      <div className="quantity-bar" />
      <div className="quantity-range">
        <span>0</span>
        <span data-testid="quantity-max">
          {formatValue(q.max)} {q.unit}
        </span>
      </div>
    </div>
  );
}

function formatValue(v: number): string {
  if (v === 0) return '0';
  const a = Math.abs(v);
  return a >= 1e4 || a < 1e-2 ? v.toExponential(2) : v.toPrecision(3);
}
