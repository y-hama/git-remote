import { useState } from 'react';
import { useActions } from '../actions';
import { t } from '../i18n';
import { useFrameStore } from '../store/frameStore';
import { useSimStore } from '../store/simStore';
import { Modal } from './FileDialogs';
import { EXPORT_LONG_SIDES, exportSize } from './ExportDialog';

/** 連番画像のダイアログ (設計 04 §8)。実時間 (表示中のフレーム) と高画質 (一時停止中に 1 枚ずつ高解像度出力) を選ぶ。 */
export function SequenceDialog({ onClose }: { onClose: () => void }) {
  const actions = useActions();
  const frameW = useFrameStore((s) => s.width);
  const frameH = useFrameStore((s) => s.height);
  const st = useSimStore((s) => s.sequenceStatus);
  const simStatus = useSimStore((s) => s.status?.status);
  const [mode, setMode] = useState<'realtime' | 'offline'>('realtime');
  const [every, setEvery] = useState(1);
  const [frames, setFrames] = useState(0);
  const [longSide, setLongSide] = useState(1920);
  const [spp, setSpp] = useState(64);
  const running = st?.state === 'running';
  const size = exportSize(longSide, frameW / Math.max(1, frameH));
  const offlineBlocked = mode === 'offline' && simStatus !== 'paused';
  const close = () => onClose();
  return (
    <Modal title={t('sequence.title')} onClose={close}>
      <div className="export-form">
        <label>
          {t('sequence.mode')}{' '}
          <select aria-label={t('sequence.mode')} value={mode} disabled={running} onChange={(e) => setMode(e.target.value as 'realtime' | 'offline')}>
            <option value="realtime">{t('sequence.realtime')}</option>
            <option value="offline">{t('sequence.offline')}</option>
          </select>
        </label>
        <label>
          {t('sequence.every')}{' '}
          <input aria-label={t('sequence.every')} type="number" min={1} value={every} disabled={running} onChange={(e) => setEvery(Math.max(1, Number(e.target.value) || 1))} />
        </label>
        <label>
          {t('sequence.frames')}{' '}
          <input aria-label={t('sequence.frames')} type="number" min={0} value={frames} disabled={running} onChange={(e) => setFrames(Math.max(0, Number(e.target.value) || 0))} />
        </label>
        {mode === 'offline' && (
          <>
            <label>
              {t('export.size')}{' '}
              <select aria-label={t('export.size')} value={longSide} disabled={running} onChange={(e) => setLongSide(Number(e.target.value))}>
                {EXPORT_LONG_SIDES.map((l) => {
                  const s = exportSize(l, frameW / Math.max(1, frameH));
                  return (
                    <option key={l} value={l}>
                      {s.width}×{s.height}
                    </option>
                  );
                })}
              </select>
            </label>
            <label>
              {t('export.samples')}{' '}
              <input aria-label={t('export.samples')} type="number" min={1} value={spp} disabled={running} onChange={(e) => setSpp(Math.max(1, Number(e.target.value) || 1))} />
            </label>
          </>
        )}
        <div className="hint">{mode === 'offline' ? t('sequence.offlineHint') : t('sequence.realtimeHint')}</div>
      </div>
      {st && (
        <div className="export-status" data-testid="sequence-status" data-state={st.state}>
          {t('sequence.saved', { n: st.saved })}
          {st.total > 0 && <> / {st.total}</>}
          {running && st.total > 0 && <> <progress max={1} value={st.fraction} aria-label={t('export.progress')} /></>}
          {st.folder && (
            <>
              {' '}
              <code data-testid="sequence-folder">{st.folder}</code>
            </>
          )}
          {st.state === 'failed' && <span className="warn"> {t('export.failed')} {st.error}</span>}
        </div>
      )}
      <div className="modal-buttons">
        {running ? (
          <button onClick={() => actions.sequenceStop()}>{t('sequence.stop')}</button>
        ) : (
          <>
            <button
              disabled={offlineBlocked || (mode === 'offline' && frames < 1)}
              onClick={() => actions.sequenceStart({ mode, every, frames, ...size, samplesPerPixel: spp })}
            >
              {t('sequence.start')}
            </button>
            <button onClick={close}>{t('common.close')}</button>
          </>
        )}
      </div>
    </Modal>
  );
}
