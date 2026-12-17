import type { Quat, Vec3 } from './camera';

/**
 * オイラー角 (度) と四元数の変換。Unity と同じく Z → X → Y の順に回す (q = qy · qx · qz)。
 * Inspector の表示用。内部は四元数で持つ (設計 03 §6)。
 */
export function eulerToQuat(deg: Vec3): Quat {
  const [x, y, z] = deg.map((d) => (d * Math.PI) / 360);
  const cx = Math.cos(x), sx = Math.sin(x), cy = Math.cos(y), sy = Math.sin(y), cz = Math.cos(z), sz = Math.sin(z);
  // qy * qx
  const ax = cy * sx, ay = sy * cx, az = -sy * sx, aw = cy * cx;
  // (qy qx) * qz
  return [ax * cz + ay * sz, ay * cz - ax * sz, aw * sz + az * cz, aw * cz - az * sz];
}

export function quatToEuler(q: Quat): Vec3 {
  const [x, y, z, w] = q;
  // R = Ry Rx Rz の成分から: m12 = -sin(X)
  const m12 = 2 * (y * z - w * x);
  const sxv = Math.max(-1, Math.min(1, -m12));
  const X = Math.asin(sxv);
  let Y: number, Z: number;
  if (Math.abs(sxv) < 0.9999999) {
    Y = Math.atan2(2 * (x * z + w * y), 1 - 2 * (x * x + y * y));
    Z = Math.atan2(2 * (x * y + w * z), 1 - 2 * (x * x + z * z));
  } else {
    // ジンバルロック: Z を 0 とし Y にまとめる
    Y = Math.atan2(-2 * (x * z - w * y), 1 - 2 * (y * y + z * z));
    Z = 0;
  }
  const d = (r: number) => (r * 180) / Math.PI;
  return [d(X), d(Y), d(Z)];
}
