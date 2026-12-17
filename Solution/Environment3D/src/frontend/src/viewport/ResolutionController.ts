import { AutoScale, renderResolution, type ResolutionMode } from './resolution';

/**
 * Scene ビューの大きさ (ResizeObserver) と倍率・描画時間から描画解像度を決め、変わったときだけ send する。
 */
export class ResolutionController {
  private observer: ResizeObserver;
  private cssW = 0;
  private cssH = 0;
  private mode: ResolutionMode = 'auto';
  private auto = new AutoScale();
  private sent = '';
  private timer: ReturnType<typeof setTimeout> | null = null;
  onAutoChanged: ((reducedTo: number | null) => void) | null = null;

  constructor(
    el: HTMLElement,
    private readonly send: (w: number, h: number) => void,
  ) {
    this.observer = new ResizeObserver((entries) => {
      const r = entries[0].contentRect;
      this.cssW = r.width;
      this.cssH = r.height;
      this.schedule();
    });
    this.observer.observe(el);
  }

  setMode(mode: ResolutionMode) {
    this.mode = mode;
    this.auto = new AutoScale();
    this.onAutoChanged?.(null);
    this.schedule();
  }

  /** 表示したフレームの描画時間と物理の時間 (ミリ秒) を報告する。自動モードのときだけ使う。 */
  reportTiming(renderMs: number, physicsMs: number) {
    if (this.mode !== 'auto') return;
    if (this.auto.update(performance.now(), renderMs, physicsMs)) {
      this.onAutoChanged?.(this.auto.reduced ? this.auto.scale : null);
      this.schedule();
    }
  }

  /** 大きさ変更のたびに送らないよう 100ms まとめる。 */
  private schedule() {
    if (this.timer) clearTimeout(this.timer);
    this.timer = setTimeout(() => this.apply(), 100);
  }

  private apply() {
    this.timer = null;
    if (this.cssW <= 0 || this.cssH <= 0) return;
    const scale = this.mode === 'auto' ? this.auto.scale : this.mode;
    const { width, height } = renderResolution(this.cssW, this.cssH, window.devicePixelRatio || 1, scale);
    const key = `${width}x${height}`;
    if (key === this.sent) return;
    this.sent = key;
    this.send(width, height);
  }

  dispose() {
    if (this.timer) clearTimeout(this.timer);
    this.observer.disconnect();
  }
}
