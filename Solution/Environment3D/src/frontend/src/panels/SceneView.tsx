import { t } from '../i18n';
import { useSimStore } from '../store/simStore';

/** Scene ビュー。画像の表示は S02-T04、カメラ操作は S02-T06 で追加する。 */
export function SceneView() {
  const status = useSimStore((s) => s.status);
  const welcome = useSimStore((s) => s.welcome);
  const lastError = useSimStore((s) => s.lastError);
  return (
    <div className="scene-view" data-testid="scene-view">
      <div className="scene-stats">
        <div>
          <span data-testid="sim-status">{status ? t(`status.${status.status}`) : '—'}</span>
        </div>
        {status && (
          <div>
            {t('scene.step')} <span data-testid="sim-step">{status.step}</span> / {t('scene.time')} {status.time.toFixed(3)} s /{' '}
            {t('toolbar.timeScale')} {status.effectiveTimeScale.toFixed(2)}x
          </div>
        )}
        {welcome && (
          <div data-testid="device">
            {t('scene.device')}: {welcome.deviceKind} {welcome.deviceName}
          </div>
        )}
        {status?.faultMessage && <div role="alert">{t('error.fault', { message: status.faultMessage })}</div>}
        {lastError && <div role="alert">{t('error.operation', { message: lastError })}</div>}
      </div>
    </div>
  );
}
