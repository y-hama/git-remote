import { expect, test } from 'vitest';
import { massInfo, massPerDensity } from '../../src/panels/mass';

// バックエンドの MassProperties のテスト (Env3D.Core.Tests) と同じ値
test('質量は中身に応じて 体積 / 殻 / 面積 × 密度', () => {
  expect(massPerDensity({ kind: 'sphere', radius: 1 })).toBeCloseTo((4 / 3) * Math.PI, 12);
  expect(massPerDensity({ kind: 'sphere', radius: 1, interior: 'shell', shellThickness: 0.1 })).toBeCloseTo((4 / 3) * Math.PI * (1 - 0.729), 12);
  expect(massPerDensity({ kind: 'sphere', radius: 1, interior: 'surface' })).toBeCloseTo(4 * Math.PI, 12);
  expect(massPerDensity({ kind: 'box', halfExtents: [1, 2, 3] }, 2)).toBeCloseTo(48 * 8, 9);
  expect(massPerDensity({ kind: 'plane' })).toBe(Infinity);
  expect(massPerDensity({ kind: 'sphere', atInfinity: true })).toBe(Infinity);
  expect(massPerDensity({ kind: 'mesh' })).toBeNull();
  expect(massInfo({ kind: 'box', halfExtents: [1, 2, 3] }, { mass: 8 }, [1, 1, 1])).toEqual({ mass: 8, density: 8 / 48, derived: 'density' });
  expect(massInfo({ kind: 'sphere', radius: 0.5 }, { density: 1000 }, [1, 1, 1]).mass).toBeCloseTo(523.5988, 3);
});
