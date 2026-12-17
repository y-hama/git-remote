import { t } from '../i18n';
import { useDiagStore } from '../store/diagStore';

/** 近似: 使用中の近似、適用範囲、現在の判定 (設計 02 §8)。 */
export function Approximations() {
  const items = useDiagStore((s) => s.approximations);
  return (
    <div className="panel-body" data-testid="panel-approximations">
      {items.length === 0 ? (
        <p className="muted">{t('approximations.empty')}</p>
      ) : (
        <table className="approx-table">
          <thead>
            <tr>
              <th>{t('approximations.name')}</th>
              <th>{t('approximations.owner')}</th>
              <th>{t('approximations.validity')}</th>
              <th>{t('approximations.state')}</th>
            </tr>
          </thead>
          <tbody>
            {items.map((a) => (
              <tr key={`${a.owner}/${a.key}`} title={a.description}>
                <td>{a.displayName}</td>
                <td>{a.owner}</td>
                <td>{a.validityText}</td>
                <td className={a.inRange ? 'sev-info' : 'sev-warning'}>
                  {a.inRange ? t('approximations.inRange') : t('approximations.outOfRange', { reason: a.reason ?? '' })}
                </td>
              </tr>
            ))}
          </tbody>
        </table>
      )}
    </div>
  );
}
