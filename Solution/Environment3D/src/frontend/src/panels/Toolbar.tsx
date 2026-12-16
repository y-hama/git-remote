import { useActions } from '../actions';
import { t } from '../i18n';
import { useSimStore } from '../store/simStore';
import { useRenderStore } from '../store/renderStore';
import { RESOLUTION_MODES, type ResolutionMode } from '../viewport/resolution';

const TIME_SCALES = [0.01, 0.1, 0.25, 0.5, 1, 2, 5, 10, 100];

/** ツールバー (設計 02 §7)。 */
export function Toolbar({ onResetLayout }: { onResetLayout: () => void }) {
  const actions = useActions();
  const conn = useSimStore((s) => s.connection);
  const status = useSimStore((s) => s.status);
  const s = status?.status;
  const open = conn === 'open';
  const canRun = open && (s === 'ready' || s === 'paused');
  const mode = useRenderStore((s) => s.mode);
  const setMode = useRenderStore((s) => s.setMode);
  const reduced = status ? status.effectiveTimeScale < status.requestedTimeScale : false;

  return (
    <header className="toolbar" role="toolbar">
      <details className="menu">
        <summary>{t('toolbar.file')}</summary>
        <div className="menu-items">
          <button disabled>{t('panel.comingSoon', { stage: 'S03' })}</button>
        </div>
      </details>
      <details className="menu">
        <summary>{t('toolbar.edit')}</summary>
        <div className="menu-items">
          <button disabled>{t('panel.comingSoon', { stage: 'S03' })}</button>
        </div>
      </details>
      <details className="menu">
        <summary>{t('toolbar.view')}</summary>
        <div className="menu-items">
          <button
            onClick={(e) => {
              onResetLayout();
              (e.currentTarget.closest('details') as HTMLDetailsElement).open = false;
            }}
          >
            {t('toolbar.resetLayout')}
          </button>
        </div>
      </details>
      <span className="sep" />
      <button title={t('toolbar.play')} aria-label={t('toolbar.play')} onClick={actions.play} disabled={!canRun}>
        ▶
      </button>
      <button title={t('toolbar.pause')} aria-label={t('toolbar.pause')} onClick={actions.pause} disabled={!open || s !== 'running'}>
        ❚❚
      </button>
      <button title={t('toolbar.step')} aria-label={t('toolbar.step')} onClick={() => actions.step(1)} disabled={!canRun}>
        ⏭
      </button>
      <button
        title={t('toolbar.reset')}
        aria-label={t('toolbar.reset')}
        onClick={actions.reset}
        disabled={!open || s === undefined || s === 'empty' || s === 'exporting' || s === 'recomputing'}
      >
        ⟲
      </button>
      <span className="sep" />
      <label>
        {t('toolbar.timeScale')}{' '}
        <select
          aria-label={t('toolbar.timeScale')}
          className={reduced ? 'reduced' : undefined}
          value={status?.requestedTimeScale ?? 1}
          disabled={!open}
          onChange={(e) => actions.setTimeScale(Number(e.target.value))}
        >
          {TIME_SCALES.map((v) => (
            <option key={v} value={v}>
              {v}x
            </option>
          ))}
        </select>
      </label>
      {status?.tooHeavy && <strong className="warn">{t('toolbar.tooHeavy')}</strong>}
      <label>
        {t('toolbar.resolution')}{' '}
        <select
          aria-label={t('toolbar.resolution')}
          value={String(mode)}
          onChange={(e) => setMode((e.target.value === 'auto' ? 'auto' : Number(e.target.value)) as ResolutionMode)}
        >
          {RESOLUTION_MODES.map((m) => (
            <option key={String(m)} value={String(m)}>
              {m === 'auto' ? t('resolution.auto') : `${m * 100}%`}
            </option>
          ))}
        </select>
      </label>
      <button disabled title={t('panel.comingSoon', { stage: 'S04' })}>
        {t('toolbar.export')}
      </button>
      <span className="grow" />
      <span>
        {t('connection.label')}: <span data-testid="connection">{t(`connection.${conn}`)}</span>
      </span>
    </header>
  );
}
