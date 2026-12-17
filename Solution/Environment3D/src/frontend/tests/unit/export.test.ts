import { expect, test } from 'vitest';
import { exportSize } from '../../src/panels/ExportDialog';

test('出力の大きさは長辺と Scene ビューの縦横比から決まる (偶数)', () => {
  expect(exportSize(1920, 16 / 9)).toEqual({ width: 1920, height: 1080 });
  expect(exportSize(7680, 16 / 9)).toEqual({ width: 7680, height: 4320 });
  expect(exportSize(3840, 0.5)).toEqual({ width: 1920, height: 3840 });
  expect(exportSize(1920, 0)).toEqual({ width: 1920, height: 1080 });
  expect(exportSize(1920, 1000).height).toBe(16);
});
