import { useEffect, useState } from 'react';
import { useActions } from '../actions';
import { t } from '../i18n';
import { useSceneStore } from '../store/sceneStore';
import { useSimStore } from '../store/simStore';
import { Modal } from './FileDialogs';

/** スナップショットを読込 (設計 06 §6.2)。一時停止中・準備完了のときだけ読み込める。 */
export function SnapshotDialog({ onClose }: { onClose: () => void }) {
  const actions = useActions();
  const list = useSimStore((s) => s.snapshots);
  const status = useSimStore((s) => s.status?.status);
  const canLoad = status === 'paused' || status === 'ready';
  useEffect(() => actions.snapshotList(), [actions]);
  return (
    <Modal title={t('snapshot.title')} onClose={onClose}>
      <div className="hint">{t('snapshot.hint')}</div>
      {list && list.files.length === 0 && <div className="hint">{t('snapshot.none')}</div>}
      <ul className="file-list" data-testid="snapshot-list">
        {list?.files.map((f) => (
          <li key={f}>
            <button
              disabled={!canLoad}
              onClick={() => {
                actions.snapshotLoad(f);
                onClose();
              }}
            >
              {f}
            </button>
          </li>
        ))}
      </ul>
      {list && <code className="hint">{list.folder}</code>}
      <div className="modal-buttons">
        <button onClick={onClose}>{t('common.close')}</button>
      </div>
    </Modal>
  );
}

/** CSV に記録 (設計 06 §6.1)。 */
export function CsvDialog({ onClose }: { onClose: () => void }) {
  const actions = useActions();
  const st = useSimStore((s) => s.csvStatus);
  const [every, setEvery] = useState(1);
  const recording = !!st?.recording;
  return (
    <Modal title={t('csv.title')} onClose={onClose}>
      <div className="export-form">
        <label>
          {t('csv.every')}{' '}
          <input aria-label={t('csv.every')} type="number" min={1} value={every} disabled={recording} onChange={(e) => setEvery(Math.max(1, Number(e.target.value) || 1))} />
        </label>
        <div className="hint">{t('csv.hint')}</div>
      </div>
      {st && (
        <div className="export-status" data-testid="csv-status" data-recording={recording ? 'true' : 'false'}>
          {recording ? t('csv.recording', { rows: st.rows }) : t('csv.saved', { rows: st.rows })} {st.path && <code>{st.path}</code>}
        </div>
      )}
      <div className="modal-buttons">
        {recording ? (
          <button onClick={() => actions.csvStop()}>{t('csv.stop')}</button>
        ) : (
          <button onClick={() => actions.csvStart(every)}>{t('csv.start')}</button>
        )}
        <button onClick={onClose}>{t('common.close')}</button>
      </div>
    </Modal>
  );
}

interface Settings {
  baseDt: number;
  gravity: number[];
  mutualGravity?: boolean;
  constants?: Record<string, number>;
  uniformGravityRadius?: number;
  integrationRoute?: string;
  [key: string]: unknown;
}

const ROUTES = ['auto', 'contact', 'conservative'];

/** 物理定数の既定値 (CODATA 2018、Env3D.Core.Units.Constants と同じ)。 */
export const DEFAULT_CONSTANTS: Record<string, number> = {
  g: 6.6743e-11,
  c: 299792458,
  kb: 1.380649e-23,
  elementaryCharge: 1.602176634e-19,
  epsilon0: 8.8541878128e-12,
  mu0: 1.25663706212e-6,
  sigmaSB: 5.670374419e-8,
  electronMass: 9.1093837015e-31,
  protonMass: 1.67262192369e-27,
};

/** シーンの設定 (時間刻み・重力・経路、設計 06 §1.1, §2)。適用は 1 回の編集 (元に戻せる)。 */
export function SceneSettingsDialog({ onClose }: { onClose: () => void }) {
  const actions = useActions();
  const scene = useSceneStore((s) => s.scene);
  const cur = (scene?.settings ?? {}) as Settings;
  const [v, setV] = useState<Settings>({
    ...cur,
    gravity: [...(cur.gravity ?? [0, -9.80665, 0])],
    mutualGravity: cur.mutualGravity ?? false,
    constants: { ...DEFAULT_CONSTANTS, ...(cur.constants ?? {}) },
    uniformGravityRadius: cur.uniformGravityRadius ?? 6.371e6,
    integrationRoute: cur.integrationRoute ?? 'auto',
  });
  const num = (key: keyof Settings, label: string) => (
    <label>
      {label}{' '}
      <input aria-label={label} type="number" value={String(v[key] as number)} onChange={(e) => setV({ ...v, [key]: Number(e.target.value) })} />
    </label>
  );
  const valid =
    v.baseDt > 0 && v.gravity.every((x) => Number.isFinite(x)) && Object.values(v.constants ?? {}).every((x) => x > 0 && Number.isFinite(x)) && (v.uniformGravityRadius ?? 0) > 0;
  return (
    <Modal title={t('settings.title')} onClose={onClose}>
      <div className="export-form">
        {num('baseDt', t('settings.baseDt'))}
        <label>
          {t('settings.gravity')}{' '}
          {[0, 1, 2].map((i) => (
            <input
              key={i}
              aria-label={`${t('settings.gravity')} ${'xyz'[i]}`}
              type="number"
              className="vec"
              value={String(v.gravity[i])}
              onChange={(e) => {
                const g = [...v.gravity];
                g[i] = Number(e.target.value);
                setV({ ...v, gravity: g });
              }}
            />
          ))}
        </label>
        {num('uniformGravityRadius', t('settings.uniformGravityRadius'))}
        <label>
          <input
            type="checkbox"
            aria-label={t('settings.mutualGravity')}
            checked={!!v.mutualGravity}
            onChange={(e) => setV({ ...v, mutualGravity: e.target.checked })}
          />{' '}
          {t('settings.mutualGravity')}
        </label>
        <label>
          {t('settings.route')}{' '}
          <select aria-label={t('settings.route')} value={v.integrationRoute} onChange={(e) => setV({ ...v, integrationRoute: e.target.value })}>
            {ROUTES.map((r) => (
              <option key={r} value={r}>
                {t(`settings.route.${r}` as 'settings.route.auto')}
              </option>
            ))}
          </select>
        </label>
        <div className="hint">{t('settings.hint')}</div>
        <fieldset className="constants" data-testid="constants">
          <legend>{t('settings.constants')}</legend>
          {Object.keys(DEFAULT_CONSTANTS).map((k) => {
            const label = t(`constants.${k}` as 'constants.g');
            const value = v.constants?.[k] ?? DEFAULT_CONSTANTS[k];
            return (
              <label key={k}>
                {label}{' '}
                <input
                  aria-label={label}
                  type="number"
                  value={String(value)}
                  onChange={(e) => setV({ ...v, constants: { ...v.constants, [k]: Number(e.target.value) } })}
                />
                {value !== DEFAULT_CONSTANTS[k] && <span className="hint"> ({t('settings.changed')})</span>}
              </label>
            );
          })}
          <div className="hint">{t('settings.constantsHint')}</div>
          <button onClick={() => setV({ ...v, constants: { ...DEFAULT_CONSTANTS } })}>{t('settings.resetConstants')}</button>
        </fieldset>
      </div>
      <div className="modal-buttons">
        <button
          disabled={!valid}
          onClick={() => {
            actions.edit([{ op: 'setSettings', value: v }], t('settings.title'));
            onClose();
          }}
        >
          {t('settings.apply')}
        </button>
        <button onClick={onClose}>{t('common.cancel')}</button>
      </div>
    </Modal>
  );
}
