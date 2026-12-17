import { useEffect, useRef } from 'react';
import uPlot from 'uplot';
import 'uplot/dist/uPlot.min.css';
import { t } from '../i18n';
import { useDiagStore } from '../store/diagStore';
import { buildGraphData } from './graphData';

const COLORS = ['#7fb3ff', '#8be08b', '#e0a0ff', '#ffb070', '#70e0e0', '#ff8fb0'];

/** グラフ: 監視量の相対誤差を対数軸で表示し、Notice / Warning の線を引く (設計 02 §8)。 */
export function Graphs() {
  const series = useDiagStore((s) => s.series);
  const notice = useDiagStore((s) => s.noticeThreshold);
  const warning = useDiagStore((s) => s.warningThreshold);
  const boxRef = useRef<HTMLDivElement>(null);
  const plotRef = useRef<uPlot | null>(null);
  const keysRef = useRef('');

  useEffect(() => {
    const box = boxRef.current;
    if (!box || series.length === 0 || typeof ResizeObserver === 'undefined') return;
    const data = buildGraphData(series, notice, warning) as uPlot.AlignedData;
    const keys = series.map((s) => `${s.key}:${s.applicable !== false}`).join('|');
    // 監視量の組が同じならデータだけ差し替える
    if (plotRef.current && keysRef.current === keys) {
      plotRef.current.setData(data);
      return;
    }
    plotRef.current?.destroy();
    keysRef.current = keys;
    const opts: uPlot.Options = {
      width: Math.max(200, box.clientWidth),
      height: Math.max(120, box.clientHeight - 30),
      scales: { x: { time: false }, y: { distr: 3 } },
      axes: [
        { stroke: '#aaa', grid: { stroke: '#333' }, label: t('graphs.step') },
        { stroke: '#aaa', grid: { stroke: '#333' }, label: t('graphs.relError'), values: (_u, v) => v.map((x) => x.toExponential(0)) },
      ],
      series: [
        {},
        ...series.map((s, i) => ({ label: s.applicable === false ? `${s.displayName} (${t('graphs.notApplicable')})` : s.displayName, stroke: COLORS[i % COLORS.length], spanGaps: true, width: 1.5 })),
        { label: t('severity.notice'), stroke: '#7fb3ff', dash: [4, 4], width: 1, points: { show: false } },
        { label: t('severity.warning'), stroke: '#f0c040', dash: [4, 4], width: 1, points: { show: false } },
      ],
      legend: { live: false },
    };
    plotRef.current = new uPlot(opts, data, box);
  }, [series, notice, warning]);

  useEffect(() => {
    const box = boxRef.current;
    if (!box || typeof ResizeObserver === 'undefined') return;
    const ro = new ResizeObserver(() => {
      plotRef.current?.setSize({ width: Math.max(200, box.clientWidth), height: Math.max(120, box.clientHeight - 30) });
    });
    ro.observe(box);
    return () => {
      ro.disconnect();
      plotRef.current?.destroy();
      plotRef.current = null;
      keysRef.current = '';
    };
  }, []);

  return (
    <div className="panel-body graphs" data-testid="panel-graphs">
      {series.length === 0 && <p className="muted">{t('graphs.empty')}</p>}
      <div ref={boxRef} className="graph-box" />
    </div>
  );
}
