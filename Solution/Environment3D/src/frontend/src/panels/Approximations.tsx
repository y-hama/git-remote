import { t } from '../i18n';

/** 近似: 使用中の近似と適用範囲 (サーバからの一覧の受信は S02-T08 で追加)。 */
export function Approximations() {
  return (
    <div className="panel-body" data-testid="panel-approximations">
      <p className="muted">{t('approximations.empty')}</p>
    </div>
  );
}
