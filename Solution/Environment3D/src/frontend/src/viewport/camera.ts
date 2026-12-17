/**
 * カメラの操作の計算 (設計 02 §4)。値はすべて倍精度 (JS の number)。
 * 向きはヨー (世界の Y 軸周り) とピッチ (カメラの右軸周り) で持ち、ロールはしない。
 * カメラ座標系は OpenGL と同じ: 前方 -Z、上 +Y、右 +X。
 */
export type Vec3 = [number, number, number];
export type Quat = [number, number, number, number];

export interface Camera {
  position: Vec3;
  yaw: number;
  pitch: number;
  fovYDeg: number;
  /** 注視点までの距離。ズーム・パン・移動の速さの基準。 */
  distance: number;
}

const MAX_PITCH = Math.PI / 2 - 1e-3;
export const MIN_DISTANCE = 1e-12;
export const MAX_DISTANCE = 1e22;

export const add = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const scale = (a: Vec3, s: number): Vec3 => [a[0] * s, a[1] * s, a[2] * s];
const clamp = (x: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, x));

export function forward(c: Camera): Vec3 {
  const cp = Math.cos(c.pitch);
  return [-Math.sin(c.yaw) * cp, Math.sin(c.pitch), -Math.cos(c.yaw) * cp];
}

export function right(c: Camera): Vec3 {
  return [Math.cos(c.yaw), 0, -Math.sin(c.yaw)];
}

export function up(c: Camera): Vec3 {
  const f = forward(c);
  const r = right(c);
  // up = right × forward
  return [r[1] * f[2] - r[2] * f[1], r[2] * f[0] - r[0] * f[2], r[0] * f[1] - r[1] * f[0]];
}

export function pivot(c: Camera): Vec3 {
  return add(c.position, scale(forward(c), c.distance));
}

/** 向きの四元数 [x,y,z,w] = ヨー (Y 軸) × ピッチ (X 軸)。 */
export function rotation(c: Camera): Quat {
  const cy = Math.cos(c.yaw / 2), sy = Math.sin(c.yaw / 2);
  const cp = Math.cos(c.pitch / 2), sp = Math.sin(c.pitch / 2);
  // qy = (0, sy, 0, cy), qp = (sp, 0, 0, cp)。qy * qp
  return [cy * sp, sy * cp, -sy * sp, cy * cp];
}

/** 四元数からヨー・ピッチを求める (ロールは捨てる)。 */
export function fromPose(position: Vec3, q: Quat, fovYDeg: number, distance: number): Camera {
  const [x, y, z, w] = q;
  // 前方 = q で (0,0,-1) を回したもの
  const fx = -(2 * (x * z + w * y));
  const fy = -(2 * (y * z - w * x));
  const fz = -(1 - 2 * (x * x + y * y));
  return {
    position: [...position] as Vec3,
    yaw: Math.atan2(-fx, -fz),
    pitch: clamp(Math.asin(clamp(fy, -1, 1)), -MAX_PITCH, MAX_PITCH),
    fovYDeg,
    distance: clamp(distance, MIN_DISTANCE, MAX_DISTANCE),
  };
}

/** その場で向きを変える (右ドラッグ)。dx, dy は画面の画素数、radPerPixel は 1 画素あたりの角度。 */
export function look(c: Camera, dx: number, dy: number, radPerPixel = 0.004): Camera {
  return { ...c, yaw: c.yaw - dx * radPerPixel, pitch: clamp(c.pitch - dy * radPerPixel, -MAX_PITCH, MAX_PITCH) };
}

/** 注視点の周りを回る (Alt + 左ドラッグ)。注視点は動かない。 */
export function orbit(c: Camera, dx: number, dy: number, radPerPixel = 0.006): Camera {
  const p = pivot(c);
  const turned = look(c, dx, dy, radPerPixel);
  return { ...turned, position: add(p, scale(forward(turned), -c.distance)) };
}

/** 平行移動 (中ドラッグ)。画面上の 1 画素が注視点の距離でちょうど 1 画素動くようにする。 */
export function pan(c: Camera, dx: number, dy: number, viewportHeightPx: number): Camera {
  const worldPerPixel = (2 * c.distance * Math.tan((c.fovYDeg * Math.PI) / 360)) / Math.max(1, viewportHeightPx);
  const move = add(scale(right(c), -dx * worldPerPixel), scale(up(c), dy * worldPerPixel));
  return { ...c, position: add(c.position, move) };
}

/** ズーム (ホイール)。注視点に近づく。steps > 0 で近づく。距離に比例した速さ。 */
export function zoom(c: Camera, steps: number, factorPerStep = 1.15): Camera {
  const p = pivot(c);
  const distance = clamp(c.distance * Math.pow(factorPerStep, -steps), MIN_DISTANCE, MAX_DISTANCE);
  return { ...c, distance, position: add(p, scale(forward(c), -distance)) };
}

/** 飛行移動 (右ドラッグ中の WASDQE)。move は (右, 上, 前) 方向の入力 (-1〜1)、dt 秒。速さは注視点の距離に比例。 */
export function fly(c: Camera, move: Vec3, dt: number, speedPerDistance = 1.0): Camera {
  const s = c.distance * speedPerDistance * dt;
  const d = add(add(scale(right(c), move[0] * s), scale([0, 1, 0], move[1] * s)), scale(forward(c), move[2] * s));
  return { ...c, position: add(c.position, d) };
}
