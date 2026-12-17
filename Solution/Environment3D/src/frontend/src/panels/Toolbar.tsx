import { useEffect, useState } from 'react';
import { useActions } from '../actions';
import { t } from '../i18n';
import { useSceneStore } from '../store/sceneStore';
import { useSimStore } from '../store/simStore';
import { duplicate, removeSelected } from './sceneOps';
import { fileCommands } from './fileCommands';
import { OpenSceneDialog, SaveSceneDialog } from './FileDialogs';
import { ExportDialog } from './ExportDialog';
import { SequenceDialog } from './SequenceDialog';
import { CsvDialog, RecomputeDialog, SceneSettingsDialog, SnapshotDialog } from './SimDialogs';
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
  const hist = useSceneStore();
  const canEdit = open && (s === 'ready' || s === 'paused');
  const files = fileCommands(actions);
  const [exportOpen, setExportOpen] = useState(false);
  const [seqOpen, setSeqOpen] = useState(false);
  const [simDialog, setSimDialog] = useState<'snapshot' | 'csv' | 'settings' | 'recompute' | null>(null);
  const exportRunning = useSimStore((s) => s.exportStatus?.state === 'running');
  const closeMenu = (e: React.MouseEvent) => {
    if ((e.target as HTMLElement).closest('button')) (e.currentTarget.closest('details') as HTMLDetailsElement).open = false;
  };

  return (
    <header className="toolbar" role="toolbar">
      {hist.dialog === 'open' && <OpenSceneDialog onClose={() => hist.setDialog(null)} />}
      {hist.dialog === 'saveAs' && <SaveSceneDialog onClose={() => hist.setDialog(null)} />}
      {exportOpen && <ExportDialog onClose={() => setExportOpen(false)} />}
      {seqOpen && <SequenceDialog onClose={() => setSeqOpen(false)} />}
      {simDialog === 'snapshot' && <SnapshotDialog onClose={() => setSimDialog(null)} />}
      {simDialog === 'csv' && <CsvDialog onClose={() => setSimDialog(null)} />}
      {simDialog === 'settings' && <SceneSettingsDialog onClose={() => setSimDialog(null)} />}
      {simDialog === 'recompute' && <RecomputeDialog onClose={() => setSimDialog(null)} />}
      <details className="menu">
        <summary>{t('toolbar.file')}</summary>
        <div className="menu-items" onClick={closeMenu}>
          <button onClick={() => files.newScene()} disabled={!canEdit}>
            {t('file.new')}
          </button>
          <button onClick={() => files.open()} disabled={!canEdit}>
            {t('file.open')} <kbd>Ctrl+O</kbd>
          </button>
          <button onClick={() => files.save()} disabled={!open}>
            {t('file.save')} <kbd>Ctrl+S</kbd>
          </button>
          <button onClick={() => files.saveAs()} disabled={!open}>
            {t('file.saveAs')} <kbd>Ctrl+Shift+S</kbd>
          </button>
          <button onClick={() => setSimDialog('settings')} disabled={!canEdit}>
            {t('file.sceneSettings')}
          </button>
          <button onClick={actions.snapshotSave} disabled={!open || !(s === 'paused' || s === 'ready')}>
            {t('file.snapshotSave')}
          </button>
          <button onClick={() => setSimDialog('snapshot')} disabled={!open}>
            {t('file.snapshotLoad')}
          </button>
          <button onClick={() => setSimDialog('csv')} disabled={!open || s === undefined || s === 'empty'}>
            {t('file.csv')}
          </button>
          <button onClick={() => setSimDialog('recompute')} disabled={!open || !(s === 'paused' || s === 'recomputing' || s === 'ready')}>
            {t('file.recompute')}
          </button>
          {hist.recent.length > 0 && <div className="menu-label">{t('file.recent')}</div>}
          {hist.recent.map((p) => (
            <button key={p} onClick={() => files.openPath(p)} disabled={!canEdit} title={p}>
              {p.split(/[\\/]/).pop()?.replace(/\.e3scene$/i, '')}
            </button>
          ))}
        </div>
      </details>
      <details className="menu">
        <summary>{t('toolbar.edit')}</summary>
        <div className="menu-items" onClick={closeMenu}>
          <button onClick={actions.undo} disabled={!canEdit || !hist.canUndo}>
            {hist.undoLabel ? t('edit.undoWith', { label: hist.undoLabel }) : t('edit.undo')} <kbd>Ctrl+Z</kbd>
          </button>
          <button onClick={actions.redo} disabled={!canEdit || !hist.canRedo}>
            {hist.redoLabel ? t('edit.redoWith', { label: hist.redoLabel }) : t('edit.redo')} <kbd>Ctrl+Y</kbd>
          </button>
          <button onClick={() => duplicate(actions, hist.selection)} disabled={!canEdit || hist.selection.length === 0}>
            {t('edit.duplicate')} <kbd>Ctrl+D</kbd>
          </button>
          <button onClick={() => hist.setClipboard([...hist.selection])} disabled={hist.selection.length === 0}>
            {t('edit.copy')} <kbd>Ctrl+C</kbd>
          </button>
          <button onClick={() => duplicate(actions, hist.clipboard)} disabled={!canEdit || hist.clipboard.length === 0}>
            {t('edit.paste')} <kbd>Ctrl+V</kbd>
          </button>
          <button onClick={() => removeSelected(actions)} disabled={!canEdit || hist.selection.length === 0}>
            {t('edit.delete')} <kbd>Delete</kbd>
          </button>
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
      <button title={`${t('edit.undo')} (Ctrl+Z)`} aria-label={t('edit.undo')} onClick={actions.undo} disabled={!canEdit || !hist.canUndo}>
        ↶
      </button>
      <button title={`${t('edit.redo')} (Ctrl+Y)`} aria-label={t('edit.redo')} onClick={actions.redo} disabled={!canEdit || !hist.canRedo}>
        ↷
      </button>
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
      <button
        title={t('toolbar.exportHint')}
        onClick={() => setExportOpen(true)}
        disabled={!open || (s !== 'paused' && !(s === 'exporting' && exportRunning))}
      >
        {t('toolbar.export')}
      </button>
      <button onClick={() => setSeqOpen(true)} disabled={!open || s === undefined || s === 'empty'}>
        {t('toolbar.sequence')}
      </button>
      <span className="sep" />
      <label title={t('toolbar.timeScaleCustom')}>
        {t('toolbar.timeScale')}{' '}
        <TimeScaleInput
          value={status?.requestedTimeScale ?? 1}
          effective={status?.effectiveTimeScale}
          reduced={reduced}
          disabled={!open}
          onCommit={actions.setTimeScale}
        />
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
      <QuantitySelect onChange={actions.setQuantity} />
      <span className="grow" />
      <span>
        {t('connection.label')}: <span data-testid="connection">{t(`connection.${conn}`)}</span>
      </span>
    </header>
  );
}

/** 時間倍率の入力 (選択肢 + 自由入力)。Enter かフォーカスを外したときに確定し、0.01〜100 に制限する。 */
function TimeScaleInput(props: { value: number; effective?: number; reduced: boolean; disabled: boolean; onCommit: (v: number) => void }) {
  const [text, setText] = useState(String(props.value));
  useEffect(() => setText(String(props.value)), [props.value]);
  const commit = () => {
    const v = Number(text);
    if (!Number.isFinite(v) || v <= 0) {
      setText(String(props.value));
      return;
    }
    const clamped = Math.min(100, Math.max(0.01, v));
    setText(String(clamped));
    if (clamped !== props.value) props.onCommit(clamped);
  };
  return (
    <>
      <input
        aria-label={t('toolbar.timeScale')}
        className={`timescale${props.reduced ? ' reduced' : ''}`}
        list="timescale-options"
        value={text}
        disabled={props.disabled}
        onChange={(e) => setText(e.target.value)}
        onBlur={commit}
        onKeyDown={(e) => e.key === 'Enter' && commit()}
      />
      x
      {props.reduced && props.effective !== undefined && <span className="warn"> ({props.effective.toFixed(2)}x)</span>}
      <datalist id="timescale-options">
        {TIME_SCALES.map((v) => (
          <option key={v} value={v} />
        ))}
      </datalist>
    </>
  );
}

/** 表示: 通常 / 物理量の色分け (サーバーが選べる量を知らせる)。 */
function QuantitySelect({ onChange }: { onChange: (q: string | null) => void }) {
  const quantity = useSimStore((s) => s.quantity);
  const available = quantity?.available ?? [];
  if (available.length === 0) return null;
  return (
    <label>
      {t('toolbar.display')}{' '}
      <select aria-label={t('toolbar.display')} value={quantity?.current ?? ''} onChange={(e) => onChange(e.target.value === '' ? null : e.target.value)}>
        <option value="">{t('display.normal')}</option>
        {available.map((q) => (
          <option key={q.key} value={q.key}>
            {q.displayName}
          </option>
        ))}
      </select>
    </label>
  );
}
