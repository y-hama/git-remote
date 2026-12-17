import { expect, test } from 'vitest';
import { forward, fromPose, look, orbit, pan, pivot, right, rotation, up, zoom, fly, type Camera, type Vec3 } from '../../src/viewport/camera';

const near = (a: number[], b: number[], eps = 1e-12) => a.forEach((x, i) => expect(Math.abs(x - b[i])).toBeLessThan(eps));
const len = (v: Vec3) => Math.hypot(...v);
const base: Camera = { position: [0, 2, 8], yaw: 0, pitch: -Math.atan2(2, 8), fovYDeg: 50, distance: Math.hypot(2, 8) };

test('基準の向き: 前方 -Z、右 +X、上 +Y。注視点は原点', () => {
  const c: Camera = { position: [0, 0, 0], yaw: 0, pitch: 0, fovYDeg: 50, distance: 1 };
  near(forward(c), [0, 0, -1]);
  near(right(c), [1, 0, 0]);
  near(up(c), [0, 1, 0]);
  near(pivot(base), [0, 0, 0], 1e-12);
});

test('四元数との相互変換 (C# の LookAt と同じ規約)', () => {
  const c: Camera = { position: [1, 2, 3], yaw: 0.7, pitch: -0.3, fovYDeg: 40, distance: 5 };
  const q = rotation(c);
  near([Math.hypot(...q)], [1]);
  const back = fromPose(c.position, q, c.fovYDeg, c.distance);
  near([back.yaw, back.pitch], [c.yaw, c.pitch]);
  // 四元数で (0,0,-1) を回したものが forward と一致
  const [x, y, z, w] = q;
  near([-(2 * (x * z + w * y)), -(2 * (y * z - w * x)), -(1 - 2 * (x * x + y * y))], forward(c));
});

test('注視点周りの回転: 注視点と距離が変わらない', () => {
  const o = orbit(base, 120, -40);
  near(pivot(o), pivot(base), 1e-9);
  near([len([o.position[0] - 0, o.position[1] - 0, o.position[2] - 0])], [base.distance], 1e-9);
  expect(o.yaw).not.toBe(base.yaw);
});

test('その場の回転: 位置が変わらず、ピッチは真上・真下で止まる', () => {
  const l = look(base, 50, 1e6);
  near(l.position, base.position);
  expect(l.pitch).toBeGreaterThan(-Math.PI / 2);
  expect(l.pitch).toBeLessThan(-Math.PI / 2 + 0.01);
});

test('パン: 画面の高さ分動かすと、注視点の距離で視野の高さ分動く', () => {
  const p = pan(base, 0, 600, 600);
  const h = 2 * base.distance * Math.tan((50 * Math.PI) / 360);
  near([len([p.position[0] - base.position[0], p.position[1] - base.position[1], p.position[2] - base.position[2]])], [h], 1e-9);
  near([p.yaw, p.pitch], [base.yaw, base.pitch]);
});

test('ズーム: 注視点は動かず、距離が倍率どおりに縮む。極端な値でも範囲内', () => {
  const z = zoom(base, 1);
  near(pivot(z), pivot(base), 1e-9);
  near([z.distance], [base.distance / 1.15], 1e-12);
  expect(zoom(base, 1e6).distance).toBeGreaterThan(0);
  expect(Number.isFinite(zoom(base, -1e6).distance)).toBe(true);
});

test('飛行: 前進は前方向に距離比例の速さ', () => {
  const f = fly(base, [0, 0, 1], 0.5);
  const d: Vec3 = [f.position[0] - base.position[0], f.position[1] - base.position[1], f.position[2] - base.position[2]];
  near([len(d)], [base.distance * 0.5], 1e-12);
  near(d.map((x) => x / len(d)), forward(base), 1e-12);
});
