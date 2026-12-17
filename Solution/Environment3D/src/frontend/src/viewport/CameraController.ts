import type { CameraMessage } from '../net/protocol.gen';
import { fly, fromPose, look, orbit, pan, rotation, zoom, type Camera, type Vec3 } from './camera';

/**
 * Scene ビューのマウス・キーボード操作をカメラに反映する (Unity 準拠、設計 02 §4)。
 * 右ドラッグ: 視点回転 / 右ドラッグ中 WASDQE: 飛行 / 中ドラッグ: パン / ホイール: ズーム / Alt+左ドラッグ: 注視点周りの回転。
 * 変更は描画の機会ごとに 1 回だけ (最大 60Hz) send に渡す。
 */
export class CameraController {
  private camera: Camera | null = null;
  private mode: 'look' | 'orbit' | 'pan' | null = null;
  private lastX = 0;
  private lastY = 0;
  private keys = new Set<string>();
  private dirty = false;
  private raf = 0;
  private lastTime = 0;
  private readonly offs: (() => void)[] = [];

  constructor(
    private readonly el: HTMLElement,
    private readonly send: (m: CameraMessage) => void,
  ) {
    const on = <K extends keyof HTMLElementEventMap>(t: K, h: (e: HTMLElementEventMap[K]) => void, opts?: AddEventListenerOptions) => {
      el.addEventListener(t, h as EventListener, opts);
      this.offs.push(() => el.removeEventListener(t, h as EventListener, opts));
    };
    const onWin = <K extends keyof WindowEventMap>(t: K, h: (e: WindowEventMap[K]) => void) => {
      window.addEventListener(t, h as EventListener);
      this.offs.push(() => window.removeEventListener(t, h as EventListener));
    };
    on('contextmenu', (e) => e.preventDefault());
    on('pointerdown', (e) => this.down(e));
    onWin('pointermove', (e) => this.move(e));
    onWin('pointerup', () => this.up());
    on('wheel', (e) => this.wheel(e), { passive: false });
    onWin('keydown', (e) => this.key(e, true));
    onWin('keyup', (e) => this.key(e, false));
  }

  /** サーバから来た状態で初期化 (または外部からの変更)。 */
  setFromServer(m: CameraMessage): void {
    this.camera = fromPose(m.position as Vec3, m.rotation as [number, number, number, number], m.fovYDeg, m.pivotDistance);
  }

  get current(): Camera | null {
    return this.camera;
  }

  private down(e: PointerEvent) {
    if (!this.camera) return;
    if (e.button === 2) this.mode = 'look';
    else if (e.button === 1) this.mode = 'pan';
    else if (e.button === 0 && e.altKey) this.mode = 'orbit';
    else return;
    e.preventDefault();
    this.lastX = e.clientX;
    this.lastY = e.clientY;
    this.el.setPointerCapture?.(e.pointerId);
    if (this.mode === 'look') this.startFlyLoop();
  }

  private move(e: PointerEvent) {
    if (!this.mode || !this.camera) return;
    const dx = e.clientX - this.lastX, dy = e.clientY - this.lastY;
    this.lastX = e.clientX;
    this.lastY = e.clientY;
    if (this.mode === 'look') this.camera = look(this.camera, dx, dy);
    else if (this.mode === 'orbit') this.camera = orbit(this.camera, dx, dy);
    else this.camera = pan(this.camera, dx, dy, this.el.clientHeight);
    this.markDirty();
  }

  private up() {
    this.mode = null;
    this.keys.clear();
  }

  private wheel(e: WheelEvent) {
    if (!this.camera) return;
    e.preventDefault();
    const steps = -e.deltaY / (e.deltaMode === 1 ? 3 : 100);
    this.camera = zoom(this.camera, steps);
    this.markDirty();
  }

  private key(e: KeyboardEvent, pressed: boolean) {
    if (this.mode !== 'look') return;
    const k = e.key.toLowerCase();
    if (!'wasdqe'.includes(k) || k.length !== 1) return;
    if (pressed) this.keys.add(k);
    else this.keys.delete(k);
    e.preventDefault();
  }

  /** 右ドラッグ中はキー入力による移動を毎フレーム反映する。 */
  private startFlyLoop() {
    this.lastTime = performance.now();
    const loop = () => {
      if (this.mode !== 'look' || !this.camera) return;
      const now = performance.now();
      const dt = Math.min(0.1, (now - this.lastTime) / 1000);
      this.lastTime = now;
      const k = this.keys;
      const m: Vec3 = [(k.has('d') ? 1 : 0) - (k.has('a') ? 1 : 0), (k.has('e') ? 1 : 0) - (k.has('q') ? 1 : 0), (k.has('w') ? 1 : 0) - (k.has('s') ? 1 : 0)];
      if (m[0] || m[1] || m[2]) {
        this.camera = fly(this.camera, m, dt);
        this.markDirty();
      }
      requestAnimationFrame(loop);
    };
    requestAnimationFrame(loop);
  }

  private markDirty() {
    this.dirty = true;
    if (!this.raf)
      this.raf = requestAnimationFrame(() => {
        this.raf = 0;
        if (!this.dirty || !this.camera) return;
        this.dirty = false;
        const c = this.camera;
        this.send({ position: [...c.position], rotation: rotation(c), fovYDeg: c.fovYDeg, pivotDistance: c.distance });
      });
  }

  dispose() {
    if (this.raf) cancelAnimationFrame(this.raf);
    this.offs.forEach((o) => o());
  }
}
