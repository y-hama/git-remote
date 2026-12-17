import { useState } from 'react';
import { useActions } from '../actions';
import { t } from '../i18n';
import { useFrameStore } from '../store/frameStore';
import { useSimStore } from '../store/simStore';
import { Modal } from './FileDialogs';

/** 長辺のプリセット (設計 04 §7: FullHD / WQHD / 4K / 5K / 8K)。 */
export const EXPORT_LONG_SIDES = [1920, 2560, 3840, 5120, 7680];

/** 長辺と縦横比 (幅/高さ) から出力の大きさを決める。偶数に丸める。 */
export function exportSize(longSide: number, aspect: number): { width: number; height: number } {
  const a = aspect > 0 && Number.isFinite(aspect) ? aspect : 16 / 9;
  const even = (v: number) => Math.max(16, Math.round(v / 2) * 2);
  return a >= 1 ? { width: even(longSide), height: even(longSide / a) } : { width: even(longSide * a), height: even(longSide) };
}

export function formatSeconds(s: number): string {
  const v = Math.max(0, Math.round(s));
  const m = Math.floor(v / 60);
  return m > 0 ? t('export.minSec', { m, s: v % 60 }) : t('export.sec', { s: v });
}

/** 高解像度出力のダイアログ。出力中は閉じられず、進捗・残り時間・中止を表示する。 */
export function ExportDialog({ onClose }: { onClose: () => void }) {
  const actions = useActions();
  const frameW = useFrameStore((s) => s.width);
  const frameH = useFrameStore((s) => s.height);
  const st = useSimStore((s) => s.exportStatus);
  const [longSide, setLongSide] = useState(1920);
  const [spp, setSpp] = useState(256);
  const [bounces, setBounces] = useState(8);
  const [png16, setPng16] = useState(false);
  const size = exportSize(longSide, frameW / Math.max(1, frameH));
  const running = st?.state === 'running';
  const close = () => {
    if (!running) onClose();
  };
  return (
    <Modal title={t('export.title')} onClose={close}>
      <div className="export-form">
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
          <input aria-label={t('export.samples')} type="number" min={1} max={65536} value={spp} disabled={running} onChange={(e) => setSpp(Math.max(1, Number(e.target.value) || 1))} />
        </label>
        <label>
          {t('export.bounces')}{' '}
          <input aria-label={t('export.bounces')} type="number" min={1} max={64} value={bounces} disabled={running} onChange={(e) => setBounces(Math.max(1, Number(e.target.value) || 1))} />
        </label>
        <label>
          <input type="checkbox" checked={png16} disabled={running} onChange={(e) => setPng16(e.target.checked)} /> {t('export.png16')}
        </label>
      </div>
      {st && (
        <div className="export-status" data-testid="export-status" data-state={st.state}>
          {running && (
            <>
              <progress max={1} value={st.fraction} aria-label={t('export.progress')} />{' '}
              {Math.floor(st.fraction * 100)}%
              {st.remainingSeconds != null && <> / {t('export.remaining')} {formatSeconds(st.remainingSeconds)}</>}
            </>
          )}
          {st.state === 'done' && (
            <>
              {t('export.done')} <code data-testid="export-path">{st.path}</code>
            </>
          )}
          {st.state === 'cancelled' && t('export.cancelled')}
          {st.state === 'failed' && (
            <span className="warn">
              {t('export.failed')} {st.error}
            </span>
          )}
        </div>
      )}
      <div className="modal-buttons">
        {running ? (
          <button onClick={() => actions.exportCancel()}>{t('export.cancel')}</button>
        ) : (
          <>
            <button onClick={() => actions.exportStart({ ...size, samplesPerPixel: spp, maxBounces: bounces, png16 })}>{t('export.start')}</button>
            <button onClick={close}>{t('common.close')}</button>
          </>
        )}
      </div>
    </Modal>
  );
}
