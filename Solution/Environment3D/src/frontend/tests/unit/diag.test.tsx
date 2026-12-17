import { act, render, screen } from '@testing-library/react';
import { expect, test } from 'vitest';
import { Approximations } from '../../src/panels/Approximations';
import { buildGraphData, LOG_FLOOR } from '../../src/panels/graphData';
import { useDiagStore } from '../../src/store/diagStore';

test('グラフのデータ: ステップの和集合、0 は下限値、閾値の線', () => {
  const data = buildGraphData(
    [
      { key: 'a', displayName: 'A', baseline: 1, lastValue: 1, maxError: 0, applicable: true, points: [{ step: 10, error: 0 }, { step: 20, error: 1e-8 }] },
      { key: 'b', displayName: 'B', baseline: 1, lastValue: 1, maxError: 0, applicable: true, points: [{ step: 20, error: 1e-4 }, { step: 30, error: Infinity }] },
    ],
    1e-6,
    1e-3,
  );
  expect(data[0]).toEqual([10, 20, 30]);
  expect(data[1]).toEqual([LOG_FLOOR, 1e-8, null]);
  expect(data[2]).toEqual([null, 1e-4, null]);
  expect(data[3]).toEqual([1e-6, 1e-6, 1e-6]);
  expect(data[4]).toEqual([1e-3, 1e-3, 1e-3]);
});

test('近似パネル: 範囲内/範囲外を表示', () => {
  render(<Approximations />);
  expect(screen.getByText('使用中の近似はありません')).toBeTruthy();
  act(() =>
    useDiagStore.getState().setApproximations([
      { key: 'pn', owner: 'relativity', displayName: 'ポストニュートン近似', description: '', validityText: 'v/c < 0.3', inRange: true, reason: null },
      { key: 'slow', owner: 'classical', displayName: '低速近似', description: '', validityText: '|v| < 1', inRange: false, reason: '速すぎる' },
    ]),
  );
  expect(screen.getByText('ポストニュートン近似')).toBeTruthy();
  expect(screen.getByText('範囲内')).toBeTruthy();
  expect(screen.getByText('範囲外: 速すぎる')).toBeTruthy();
});
