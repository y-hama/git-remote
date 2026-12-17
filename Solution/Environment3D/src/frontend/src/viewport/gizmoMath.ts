/**
 * 選択とギズモの計算 (設計 03 §4)。値はすべて倍精度 (JS の number)。three.js に依存しない (単体テストできるように)。
 * 送る値は「元の配置 (倍精度) + 変位」。
 */
import { forward, right, up, type Camera, type Quat, type Vec3 } from './camera';
import type { EntityDoc, SceneDoc } from '../store/sceneStore';

export interface Xform {
  position: Vec3;
  rotation: Quat;
  scale: Vec3;
}

export type GizmoMode = 'translate' | 'rotate' | 'scale';
export type GizmoSpace = 'world' | 'local';

export const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const addv = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const mul = (a: Vec3, s: number): Vec3 => [a[0] * s, a[1] * s, a[2] * s];
export const dot = (a: Vec3, b: Vec3) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const cross = (a: Vec3, b: Vec3): Vec3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
export const len = (a: Vec3) => Math.sqrt(dot(a, a));
export const norm = (a: Vec3): Vec3 => {
  const l = len(a);
  return l > 0 ? mul(a, 1 / l) : [0, 0, 0];
};

export function qmul(a: Quat, b: Quat): Quat {
  const [ax, ay, az, aw] = a;
  const [bx, by, bz, bw] = b;
  return [
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
    aw * bw - ax * bx - ay * by - az * bz,
  ];
}
export const qconj = (q: Quat): Quat => [-q[0], -q[1], -q[2], q[3]];
export function qnorm(q: Quat): Quat {
  const l = Math.hypot(q[0], q[1], q[2], q[3]);
  return l > 0 ? [q[0] / l, q[1] / l, q[2] / l, q[3] / l] : [0, 0, 0, 1];
}
export function qaxis(axis: Vec3, angle: number): Quat {
  const s = Math.sin(angle / 2);
  const n = norm(axis);
  return [n[0] * s, n[1] * s, n[2] * s, Math.cos(angle / 2)];
}
export function rotate(q: Quat, v: Vec3): Vec3 {
  const p = qmul(qmul(q, [v[0], v[1], v[2], 0]), qconj(q));
  return [p[0], p[1], p[2]];
}

const AXES: Vec3[] = [
  [1, 0, 0],
  [0, 1, 0],
  [0, 0, 1],
];

export const toXform = (e: EntityDoc): Xform => ({
  position: [...e.transform.position] as Vec3,
  rotation: [...e.transform.rotation] as Quat,
  scale: [...e.transform.scale] as Vec3,
});

/** 親の配置に子の (局所の) 配置を重ねる。拡大は成分ごとの積 (バックエンドの SceneGraph と同じ)。 */
export function compose(p: Xform, c: Xform): Xform {
  const sp: Vec3 = [c.position[0] * p.scale[0], c.position[1] * p.scale[1], c.position[2] * p.scale[2]];
  return {
    position: addv(p.position, rotate(p.rotation, sp)),
    rotation: qnorm(qmul(p.rotation, c.rotation)),
    scale: [p.scale[0] * c.scale[0], p.scale[1] * c.scale[1], p.scale[2] * c.scale[2]],
  };
}

/** compose(parent, x) = world となる x。 */
export function relative(p: Xform, w: Xform): Xform {
  const inv = qconj(p.rotation);
  const d = rotate(inv, sub(w.position, p.position));
  return {
    position: [d[0] / p.scale[0], d[1] / p.scale[1], d[2] / p.scale[2]],
    rotation: qnorm(qmul(inv, w.rotation)),
    scale: [w.scale[0] / p.scale[0], w.scale[1] / p.scale[1], w.scale[2] / p.scale[2]],
  };
}

export const IDENTITY: Xform = { position: [0, 0, 0], rotation: [0, 0, 0, 1], scale: [1, 1, 1] };

/** 親の世界での配置 (なければ原点)。 */
export function parentWorld(scene: SceneDoc, e: EntityDoc): Xform {
  if (e.parent == null) return IDENTITY;
  const p = scene.entities.find((x) => x.id === e.parent);
  return p ? worldXform(scene, p) : IDENTITY;
}

export function worldXform(scene: SceneDoc, e: EntityDoc): Xform {
  const seen = new Set<number>();
  let t = toXform(e);
  let cur: EntityDoc | undefined = e;
  while (cur && cur.parent != null && !seen.has(cur.id)) {
    seen.add(cur.id);
    const pid: number = cur.parent;
    cur = scene.entities.find((x) => x.id === pid);
    if (cur) t = compose(toXform(cur), t);
  }
  return t;
}

/** 画面上の点 (u, v は 0〜1、左上が原点) を通る光線の方向。バックエンドの CameraState.RayDirection と同じ式。 */
export function rayDirection(c: Camera, u: number, v: number, aspect: number): Vec3 {
  const tan = Math.tan((c.fovYDeg * Math.PI) / 360);
  const sx = (u * 2 - 1) * tan * aspect;
  const sy = (1 - v * 2) * tan;
  return norm(addv(addv(forward(c), mul(right(c), sx)), mul(up(c), sy)));
}

/** 世界の点の画面座標 (u, v)。カメラの後ろなら null。 */
export function project(c: Camera, p: Vec3, aspect: number): [number, number] | null {
  const d = sub(p, c.position);
  const z = dot(d, forward(c));
  if (z <= 0) return null;
  const tan = Math.tan((c.fovYDeg * Math.PI) / 360);
  return [(dot(d, right(c)) / z / (tan * aspect) + 1) / 2, (1 - dot(d, up(c)) / z / tan) / 2];
}

/** ギズモの軸 (世界座標、正規化)。 */
export function gizmoAxes(world: Xform, space: GizmoSpace): Vec3[] {
  return space === 'world' ? AXES : AXES.map((a) => rotate(world.rotation, a));
}

/** 光線と直線 (点 o、方向 a) の最接近点での直線上のパラメータ。光線と直線がほぼ平行なら null。 */
export function closestOnLine(ro: Vec3, rd: Vec3, o: Vec3, a: Vec3): number | null {
  const w = sub(ro, o);
  const b = dot(rd, a);
  const denom = 1 - b * b;
  if (denom < 1e-9) return null;
  const d = dot(rd, w);
  const e = dot(a, w);
  return (e - b * d) / denom;
}

/** 光線と平面 (点 o、法線 n) の交点。 */
export function rayPlane(ro: Vec3, rd: Vec3, o: Vec3, n: Vec3): Vec3 | null {
  const den = dot(rd, n);
  if (Math.abs(den) < 1e-12) return null;
  const t = dot(sub(o, ro), n) / den;
  return t > 0 ? addv(ro, mul(rd, t)) : null;
}

export const snap = (x: number, step: number) => Math.round(x / step) * step;

export interface SnapSettings {
  move: number;
  rotateDeg: number;
  scale: number;
}
export const DEFAULT_SNAP: SnapSettings = { move: 0.1, rotateDeg: 15, scale: 0.1 };

/** ドラッグの掴んだもの。axis は 0..2、plane は法線の軸、uniform は一様拡大。 */
export type Handle = { kind: 'axis' | 'plane' | 'ring' | 'scale'; axis: number } | { kind: 'uniform' };

export interface DragStart {
  handle: Handle;
  /** ドラッグ開始時の世界の配置。 */
  world: Xform;
  axes: Vec3[];
  /** 開始時の光線で求めた基準 (直線のパラメータ、平面の交点など)。 */
  anchor: Vec3 | number;
  /** ギズモの見かけの大きさ (世界の長さ)。一様拡大の感度に使う。 */
  size: number;
  /** 一様拡大のときの開始時の画面座標 (u, v)。 */
  screen?: [number, number];
  /** 不均一な拡大を許すか (箱とメッシュのみ、設計 03 §1)。 */
  nonUniform: boolean;
}

/** ドラッグ開始時の基準を求める。光線がギズモと平行に近くて決められなければ null。 */
export function beginDrag(handle: Handle, world: Xform, space: GizmoSpace, ro: Vec3, rd: Vec3, size: number, nonUniform: boolean, screen?: [number, number]): DragStart | null {
  const axes = gizmoAxes(world, space === 'local' || handle.kind === 'scale' || handle.kind === 'uniform' ? 'local' : 'world');
  const o = world.position;
  let anchor: Vec3 | number | null = null;
  if (handle.kind === 'axis' || handle.kind === 'scale') anchor = closestOnLine(ro, rd, o, axes[handle.axis]);
  else if (handle.kind === 'plane' || handle.kind === 'ring') anchor = rayPlane(ro, rd, o, axes[handle.axis]);
  else anchor = 0;
  if (anchor === null) return null;
  return { handle, world, axes, anchor, size, screen, nonUniform };
}

/** ドラッグ中の光線から新しい世界の配置を求める。snapOn なら刻みに丸める。 */
export function dragTo(s: DragStart, ro: Vec3, rd: Vec3, snapOn: boolean, snapCfg: SnapSettings = DEFAULT_SNAP, screen?: [number, number]): Xform {
  const w = s.world;
  const o = w.position;
  const h = s.handle;
  if (h.kind === 'axis') {
    const t = closestOnLine(ro, rd, o, s.axes[h.axis]);
    if (t === null) return w;
    let d = t - (s.anchor as number);
    if (snapOn) d = snap(d, snapCfg.move);
    return { ...w, position: addv(o, mul(s.axes[h.axis], d)) };
  }
  if (h.kind === 'plane') {
    const p = rayPlane(ro, rd, o, s.axes[h.axis]);
    if (!p) return w;
    let d = sub(p, s.anchor as Vec3);
    if (snapOn) {
      // 平面内の 2 軸それぞれで丸める
      const [a, b] = [0, 1, 2].filter((i) => i !== h.axis).map((i) => s.axes[i]);
      d = addv(mul(a, snap(dot(d, a), snapCfg.move)), mul(b, snap(dot(d, b), snapCfg.move)));
    }
    return { ...w, position: addv(o, d) };
  }
  if (h.kind === 'ring') {
    const n = s.axes[h.axis];
    const p = rayPlane(ro, rd, o, n);
    if (!p) return w;
    const a = norm(sub(s.anchor as Vec3, o));
    const b = norm(sub(p, o));
    let ang = Math.atan2(dot(cross(a, b), n), dot(a, b));
    if (snapOn) ang = snap(ang, (snapCfg.rotateDeg * Math.PI) / 180);
    return { ...w, rotation: qnorm(qmul(qaxis(n, ang), w.rotation)) };
  }
  // 拡大
  let f: number;
  if (h.kind === 'scale') {
    const t = closestOnLine(ro, rd, o, s.axes[h.axis]);
    if (t === null) return w;
    f = 1 + (t - (s.anchor as number)) / s.size;
  } else {
    const st = s.screen ?? [0, 0];
    const cur = screen ?? st;
    f = 1 + ((cur[0] - st[0]) - (cur[1] - st[1])) * 4;
  }
  if (snapOn) f = snap(f, snapCfg.scale);
  f = Math.max(f, 1e-3);
  const sc: Vec3 = [...w.scale] as Vec3;
  if (h.kind === 'scale' && s.nonUniform) sc[h.axis] *= f;
  else for (let i = 0; i < 3; i++) sc[i] *= f;
  return { ...w, scale: sc };
}
