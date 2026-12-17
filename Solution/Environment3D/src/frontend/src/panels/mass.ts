/**
 * 形と中身から質量を求める (設計 04 §4.2)。バックエンドの MassProperties (Env3D.Core) と同じ式。
 * solid: 密度 × 体積、shell: 密度 × (外 − 内側へ厚さ分縮めた体積)、surface: 面密度 × 面積。無限のものは Infinity。
 * 拡大は体積比の 3 乗根を均一な拡大とみなす。メッシュは計算しない (null)。
 */
export interface ShapeDoc {
  kind?: string;
  radius?: number;
  halfExtents?: number[];
  halfHeight?: number;
  interior?: string;
  shellThickness?: number;
  atInfinity?: boolean;
}

const r0 = (s: ShapeDoc) => s.radius ?? 0.5;
const he = (s: ShapeDoc) => s.halfExtents ?? [0.5, 0.5, 0.5];
const hh = (s: ShapeDoc) => s.halfHeight ?? 0.5;

export function volume(s: ShapeDoc): number | null {
  const r = r0(s);
  switch (s.kind ?? 'sphere') {
    case 'sphere': return (4 / 3) * Math.PI * r ** 3;
    case 'box': { const h = he(s); return 8 * h[0] * h[1] * h[2]; }
    case 'cylinder': return Math.PI * r * r * 2 * hh(s);
    case 'capsule': return Math.PI * r * r * 2 * hh(s) + (4 / 3) * Math.PI * r ** 3;
    case 'mesh': return null;
    default: return Infinity;
  }
}

export function area(s: ShapeDoc): number | null {
  const r = r0(s);
  switch (s.kind ?? 'sphere') {
    case 'sphere': return 4 * Math.PI * r * r;
    case 'box': { const h = he(s); return 8 * (h[0] * h[1] + h[1] * h[2] + h[2] * h[0]); }
    case 'cylinder': return 2 * Math.PI * r * 2 * hh(s) + 2 * Math.PI * r * r;
    case 'capsule': return 2 * Math.PI * r * 2 * hh(s) + 4 * Math.PI * r * r;
    case 'mesh': return null;
    default: return Infinity;
  }
}

export function effectiveInterior(s: ShapeDoc): string {
  if (s.kind === 'plane') return 'surface';
  return s.interior === 'shell' || s.interior === 'surface' ? s.interior : 'solid';
}

/** 密度 1 のときの質量 (= 体積、殻の体積、または面積)。 */
export function massPerDensity(s: ShapeDoc, scale = 1): number | null {
  if (s.atInfinity) return Infinity;
  const k3 = scale ** 3;
  switch (effectiveInterior(s)) {
    case 'surface': { const a = area(s); return a === null ? null : a * scale * scale; }
    case 'shell': {
      const v = volume(s);
      if (v === null) return null;
      const t = s.shellThickness ?? 0.01;
      const inner: ShapeDoc = {
        kind: s.kind,
        radius: Math.max(0, r0(s) - t),
        halfExtents: he(s).map((x) => Math.max(0, x - t)),
        halfHeight: s.kind === 'capsule' ? hh(s) : Math.max(0, hh(s) - t),
      };
      return k3 * (v - (volume(inner) ?? 0));
    }
    default: { const v = volume(s); return v === null ? null : k3 * v; }
  }
}

/** 表示用: 質量の指定があれば逆算した密度、なければ計算した質量。 */
export function massInfo(shape: ShapeDoc | undefined, phys: { density?: number; mass?: number | null }, scaleXYZ: number[]):
  { mass: number | null; density: number | null; derived: 'mass' | 'density' } {
  const scale = Math.cbrt(Math.abs(scaleXYZ[0] * scaleXYZ[1] * scaleXYZ[2])) || 1;
  const per = shape ? massPerDensity(shape, scale) : null;
  if (phys.mass != null) return { mass: phys.mass, density: per && Number.isFinite(per) ? phys.mass / per : null, derived: 'density' };
  const d = phys.density ?? 1000;
  return { mass: per === null ? null : d * per, density: d, derived: 'mass' };
}
