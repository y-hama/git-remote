import { t } from '../i18n';
import { useDiagStore } from '../store/diagStore';

/** グラフ: 監視量の相対誤差。グラフ描画 (uPlot) は S02-T08 で追加する。 */
export function Graphs() {
  const series = useDiagStore((s) => s.series);
  return (
    <div className="panel-body" data-testid="panel-graphs">
      {series.length === 0 ? (
        <p className="muted">{t('graphs.empty')}</p>
      ) : (
        <table>
          <tbody>
            {series.map((s) => (
              <tr key={s.key}>
                <td>{s.displayName}</td>
                <td>{s.points.at(-1)?.error.toExponential(2) ?? '—'}</td>
                <td>max {s.maxError.toExponential(2)}</td>
              </tr>
            ))}
          </tbody>
        </table>
      )}
    </div>
  );
}
