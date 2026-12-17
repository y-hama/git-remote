import type { InvariantSeries } from '../net/protocol.gen';

/** 対数軸に載せるため、0 以下や非有限の値はこの値に置き換える (倍精度の丸め誤差程度)。 */
export const LOG_FLOOR = 1e-17;

/**
 * uPlot に渡すデータを作る。x はステップ (全監視量の和集合、昇順)、y は監視量ごとの相対誤差。
 * そのステップに値がなければ null (線を途切れさせない設定で描く)。最後に Notice / Warning の閾値の水平線を足す。
 */
export function buildGraphData(series: InvariantSeries[], notice: number, warning: number): (number | null)[][] {
  const steps = [...new Set(series.flatMap((s) => s.points.map((p) => p.step)))].sort((a, b) => a - b);
  const index = new Map(steps.map((s, i) => [s, i]));
  const ys = series.map((s) => {
    const y: (number | null)[] = new Array(steps.length).fill(null);
    for (const p of s.points) {
      const v = p.error;
      y[index.get(p.step)!] = Number.isFinite(v) ? Math.max(v, LOG_FLOOR) : null;
    }
    return y;
  });
  return [steps, ...ys, steps.map(() => notice), steps.map(() => warning)];
}
