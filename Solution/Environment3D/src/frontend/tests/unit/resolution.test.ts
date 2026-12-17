import { expect, test } from 'vitest';
import { AutoScale, MAX_PIXELS, renderResolution } from '../../src/viewport/resolution';

test('100%: 表示領域 × DPI に一致 (8 の倍数)', () => {
  expect(renderResolution(800, 600, 1, 1)).toEqual({ width: 800, height: 600 });
  expect(renderResolution(800, 450, 1.5, 1)).toEqual({ width: 1200, height: 672 }); // 675 → 672
});

test('倍率 50% で半分', () => {
  expect(renderResolution(1280, 720, 1, 0.5)).toEqual({ width: 640, height: 360 });
});

test('上限は FullHD の画素数 (縦横比を保つ)', () => {
  const r = renderResolution(2560, 1440, 2, 1); // 5120×2880 を縮める
  expect(r.width * r.height).toBeLessThanOrEqual(MAX_PIXELS);
  expect(r.width / r.height).toBeCloseTo(16 / 9, 1);
  expect(r.width).toBeGreaterThan(1900);
  const tall = renderResolution(1000, 3000, 1, 1);
  expect(tall.width * tall.height).toBeLessThanOrEqual(MAX_PIXELS);
  expect(tall.height / tall.width).toBeCloseTo(3, 1);
});

test('下限は長辺 320', () => {
  expect(renderResolution(200, 100, 1, 0.25)).toEqual({ width: 320, height: 160 });
  const r = renderResolution(1000, 500, 1, 0.25);
  expect(Math.max(r.width, r.height)).toBe(320);
});

test('結果は 8 の倍数', () => {
  for (const [w, h, d, s] of [[1013, 577, 1.25, 0.75], [333, 999, 1, 1], [1920, 1080, 1, 1]]) {
    const r = renderResolution(w, h, d, s);
    expect(r.width % 8).toBe(0);
    expect(r.height % 8).toBe(0);
  }
});

test('自動: 重ければ下げ、軽ければ上げる。0.5 秒に 1 回まで', () => {
  const a = new AutoScale();
  expect(a.update(0, 30, 0)).toBe(true); // 予算 16.7ms を大きく超える
  expect(a.scale).toBeLessThan(1);
  expect(a.reduced).toBe(true);
  const s1 = a.scale;
  expect(a.update(100, 30, 0)).toBe(false); // 0.5 秒以内は変えない
  expect(a.scale).toBe(s1);
  expect(a.update(700, 1, 0)).toBe(true); // 軽い → 上げる
  expect(a.scale).toBeGreaterThan(s1);
  for (let t = 1300; t < 20000; t += 600) a.update(t, 1, 0);
  expect(a.scale).toBe(1);
  expect(a.reduced).toBe(false);
  // 物理が重いと予算が減る
  const b = new AutoScale();
  expect(b.update(0, 8, 12)).toBe(true);
  expect(b.scale).toBeLessThan(1);
  // ヒステリシス: 予算の 50%〜90% の間では変えない
  const c = new AutoScale();
  c.scale = 0.5;
  expect(c.update(0, 12, 0)).toBe(false);
});
