/** 描画解像度の計算 (設計 02 §5, FR-07)。 */
export type ResolutionMode = 'auto' | 0.25 | 0.5 | 0.75 | 1;

export const RESOLUTION_MODES: ResolutionMode[] = ['auto', 0.25, 0.5, 0.75, 1];
/** 上限: FullHD の画素数。 */
export const MAX_PIXELS = 1920 * 1080;
/** 下限: 長辺 320 画素。 */
export const MIN_LONG_SIDE = 320;

const round8 = (x: number) => Math.max(8, Math.round(x / 8) * 8);

/**
 * 表示領域 (CSS ピクセル × DPI 倍率) と倍率から描画解像度を決める。
 * 縦横比は表示領域と同じ (8 の倍数に丸めた分の誤差を除く)。画素数は FullHD 以下、長辺は 320 以上。
 */
export function renderResolution(cssWidth: number, cssHeight: number, dpr: number, scale: number): { width: number; height: number } {
  const vw = Math.max(1, cssWidth * dpr);
  const vh = Math.max(1, cssHeight * dpr);
  let w = vw * scale;
  let h = vh * scale;
  // 画素数の上限
  const pixels = w * h;
  if (pixels > MAX_PIXELS) {
    const k = Math.sqrt(MAX_PIXELS / pixels);
    w *= k;
    h *= k;
  }
  // 長辺の下限 (表示領域そのものが小さい場合も 320 に引き上げ、表示側で縮小する)
  const long = Math.max(w, h);
  if (long < MIN_LONG_SIDE) {
    const k = MIN_LONG_SIDE / long;
    w *= k;
    h *= k;
  }
  let W = round8(w);
  let H = round8(h);
  // 丸めで上限を超えたら 8 ずつ減らす
  while (W * H > MAX_PIXELS) {
    if (W >= H) W -= 8;
    else H -= 8;
  }
  return { width: W, height: H };
}

/**
 * 自動モードの倍率の調整。描画時間が予算 (16.7ms − 物理の時間) を超えたら下げ、十分余裕があれば上げる。
 * 変更は 0.5 秒に 1 回まで。下げる (予算の 90% 超) と上げる (予算の 50% 未満) の間にヒステリシスを持たせる。
 */
export class AutoScale {
  scale = 1;
  private lastChange = -Infinity;
  static readonly MIN = 0.25;
  static readonly MAX = 1;

  /** 変更したら true。 */
  update(nowMs: number, renderMs: number, physicsMs: number, frameMs = 1000 / 60): boolean {
    if (nowMs - this.lastChange < 500) return false;
    const budget = Math.max(2, frameMs - physicsMs);
    let next = this.scale;
    if (renderMs > budget * 0.9) next = Math.max(AutoScale.MIN, this.scale * Math.sqrt((budget * 0.7) / renderMs));
    else if (renderMs < budget * 0.5) next = Math.min(AutoScale.MAX, this.scale * 1.1);
    if (Math.abs(next - this.scale) < 1e-3) return false;
    this.scale = next;
    this.lastChange = nowMs;
    return true;
  }

  /** 負荷のために下げているか (画面左上に表示する)。 */
  get reduced(): boolean {
    return this.scale < AutoScale.MAX - 1e-3;
  }
}
