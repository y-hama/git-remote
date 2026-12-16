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
