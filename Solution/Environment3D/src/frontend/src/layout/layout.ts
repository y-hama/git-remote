import type { DockviewApi } from 'dockview-react';
import { t } from '../i18n';

export const LAYOUT_STORAGE_KEY = 'env3d.layout.v1';

/** パネルの定義 (id = component 名)。 */
export const PANELS = ['scene', 'hierarchy', 'inspector', 'console', 'graphs', 'approximations'] as const;
export type PanelId = (typeof PANELS)[number];

/** 既定の配置 (Unity 参考): 中央 Scene、左 Hierarchy、右 Inspector、下 Console/グラフ/近似のタブ。 */
export function applyDefaultLayout(api: DockviewApi): void {
  api.clear();
  api.addPanel({ id: 'scene', component: 'scene', title: t('panel.scene') });
  api.addPanel({ id: 'hierarchy', component: 'hierarchy', title: t('panel.hierarchy'), position: { referencePanel: 'scene', direction: 'left' }, initialWidth: 220 });
  api.addPanel({ id: 'inspector', component: 'inspector', title: t('panel.inspector'), position: { referencePanel: 'scene', direction: 'right' }, initialWidth: 300 });
  api.addPanel({ id: 'console', component: 'console', title: t('panel.console'), position: { referencePanel: 'scene', direction: 'below' }, initialHeight: 200 });
  api.addPanel({ id: 'graphs', component: 'graphs', title: t('panel.graphs'), position: { referencePanel: 'console', direction: 'within' } });
  api.addPanel({ id: 'approximations', component: 'approximations', title: t('panel.approximations'), position: { referencePanel: 'console', direction: 'within' } });
  api.getPanel('console')?.api.setActive();
}

/** 保存済みの配置を読み込む。壊れていたり Scene がなければ既定に戻す (閉じたパネルは「レイアウトを初期化」で戻る)。 */
export function restoreLayout(api: DockviewApi, storage: Storage = localStorage): boolean {
  const json = storage.getItem(LAYOUT_STORAGE_KEY);
  if (json) {
    try {
      api.fromJSON(JSON.parse(json));
      if (api.getPanel('scene')) return true;
    } catch {
      /* 既定に戻す */
    }
  }
  applyDefaultLayout(api);
  return false;
}

export function saveLayout(api: DockviewApi, storage: Storage = localStorage): void {
  storage.setItem(LAYOUT_STORAGE_KEY, JSON.stringify(api.toJSON()));
}

export function resetLayout(api: DockviewApi, storage: Storage = localStorage): void {
  storage.removeItem(LAYOUT_STORAGE_KEY);
  applyDefaultLayout(api);
  saveLayout(api, storage);
}
