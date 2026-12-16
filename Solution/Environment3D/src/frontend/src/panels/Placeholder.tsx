import { t } from '../i18n';

/** S03 で実装するパネルの枠。 */
export function Placeholder({ stage, testId }: { stage: string; testId: string }) {
  return (
    <div className="panel-body muted" data-testid={testId}>
      {t('panel.comingSoon', { stage })}
    </div>
  );
}
