import type { DockviewApi } from 'dockview-react';
import { expect, test } from 'vitest';
import { LAYOUT_STORAGE_KEY, restoreLayout, resetLayout, saveLayout } from '../../src/layout/layout';

/** dockview の API の最小限の偽物。 */
function fakeApi() {
  let panels: string[] = [];
  const api = {
    clear: () => (panels = []),
    addPanel: (o: { id: string }) => panels.push(o.id),
    getPanel: (id: string) => (panels.includes(id) ? { api: { setActive() {} } } : undefined),
    toJSON: () => ({ panels }),
    fromJSON: (j: { panels: string[] }) => {
      if (!Array.isArray(j.panels)) throw new Error('bad');
      panels = [...j.panels];
    },
    get panels() {
      return panels;
    },
  };
  return api as unknown as DockviewApi & { panels: string[] };
}

function memStorage(): Storage {
  const m = new Map<string, string>();
  return {
    getItem: (k) => m.get(k) ?? null,
    setItem: (k, v) => void m.set(k, v),
    removeItem: (k) => void m.delete(k),
    clear: () => m.clear(),
    key: () => null,
    get length() {
      return m.size;
    },
  };
}

test('保存がなければ既定の 6 パネル', () => {
  const api = fakeApi();
  expect(restoreLayout(api, memStorage())).toBe(false);
  expect(api.panels).toEqual(['scene', 'hierarchy', 'inspector', 'console', 'graphs', 'approximations']);
});

test('保存した配置を復元し、初期化で既定に戻す', () => {
  const st = memStorage();
  const api = fakeApi();
  restoreLayout(api, st);
  api.fromJSON({ panels: ['scene', 'console'] } as never);
  saveLayout(api, st);
  const api2 = fakeApi();
  expect(restoreLayout(api2, st)).toBe(true);
  expect(api2.panels).toEqual(['scene', 'console']);
  resetLayout(api2, st);
  expect(api2.panels).toHaveLength(6);
  expect(JSON.parse(st.getItem(LAYOUT_STORAGE_KEY)!).panels).toHaveLength(6);
});

test('壊れた保存データは既定に戻す', () => {
  const st = memStorage();
  st.setItem(LAYOUT_STORAGE_KEY, '{not json');
  const api = fakeApi();
  expect(restoreLayout(api, st)).toBe(false);
  expect(api.panels).toHaveLength(6);
});
