import { useState } from 'react';
import { t } from '../i18n';
import type { SeverityKind } from '../net/protocol.gen';
import { useDiagStore } from '../store/diagStore';

const SEVERITIES: SeverityKind[] = ['info', 'notice', 'warning', 'error'];

/** Console: diag.event の一覧。重要度で絞り込む (設計 02 §8)。 */
export function Console() {
  const events = useDiagStore((s) => s.events);
  const [shown, setShown] = useState<Record<SeverityKind, boolean>>({ info: true, notice: true, warning: true, error: true });
  const list = events.filter((e) => shown[e.severity]);
  return (
    <div className="panel-body" data-testid="panel-console">
      <div className="filters" aria-label={t('console.filter')}>
        {SEVERITIES.map((s) => (
          <label key={s} className={`sev-${s}`}>
            <input type="checkbox" checked={shown[s]} onChange={(e) => setShown({ ...shown, [s]: e.target.checked })} />
            {t(`severity.${s}`)}
          </label>
        ))}
      </div>
      {list.length === 0 ? (
        <p className="muted">{t('console.empty')}</p>
      ) : (
        <ul className="console-list">
          {list.map((e, i) => (
            <li key={i} className={`sev-${e.severity}`}>
              <span className="step">#{e.step}</span> [{t(`severity.${e.severity}`)}] {e.message}
            </li>
          ))}
        </ul>
      )}
    </div>
  );
}
