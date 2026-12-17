import { useEffect, useState } from 'react';
import { useActions } from '../actions';
import { t } from '../i18n';
import { useSceneStore } from '../store/sceneStore';

/** ブラウザ (開発用) で開く: サーバの scenes/ フォルダの一覧から選ぶ (設計 03 §7)。 */
export function OpenSceneDialog({ onClose }: { onClose: () => void }) {
  const actions = useActions();
  const files = useSceneStore((s) => s.files);
  useEffect(() => {
    actions.listScenes();
  }, [actions]);
  return (
    <Modal title={t('file.openTitle')} onClose={onClose}>
      {files.length === 0 ? (
        <p className="muted">{t('file.noFiles')}</p>
      ) : (
        <ul className="file-list" data-testid="file-list">
          {files.map((f) => (
            <li key={f.path}>
              <button
                onClick={() => {
                  actions.openScene(f.path);
                  onClose();
                }}
              >
                {f.sample && <span className="tag">{t('file.sample')}</span>} {f.name} <span className="muted">{f.path}</span>
              </button>
            </li>
          ))}
        </ul>
      )}
    </Modal>
  );
}

/** ブラウザで名前を付けて保存: scenes/ からの相対パスを入れる。 */
export function SaveSceneDialog({ onClose }: { onClose: () => void }) {
  const actions = useActions();
  const current = useSceneStore((s) => s.path);
  const [name, setName] = useState(current?.replace(/\.e3scene$/i, '') ?? t('file.untitled'));
  const ok = name.trim() !== '' && !name.includes('..');
  const submit = () => {
    if (!ok) return;
    actions.saveScene(name.trim());
    onClose();
  };
  return (
    <Modal title={t('file.saveAsTitle')} onClose={onClose}>
      <p className="muted">{t('file.saveAsHint')}</p>
      <input
        autoFocus
        aria-label={t('file.fileName')}
        value={name}
        onChange={(e) => setName(e.target.value)}
        onKeyDown={(e) => e.key === 'Enter' && submit()}
      />
      <div className="modal-buttons">
        <button onClick={submit} disabled={!ok}>
          {t('file.save')}
        </button>
        <button onClick={onClose}>{t('common.cancel')}</button>
      </div>
    </Modal>
  );
}

export function Modal({ title, onClose, children }: { title: string; onClose: () => void; children: React.ReactNode }) {
  return (
    <div className="modal-back" onClick={onClose} onKeyDown={(e) => e.key === 'Escape' && onClose()}>
      <div className="modal" role="dialog" aria-label={title} onClick={(e) => e.stopPropagation()}>
        <h3>{title}</h3>
        {children}
      </div>
    </div>
  );
}
