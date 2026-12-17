import { act, fireEvent, render, screen } from '@testing-library/react';
import { expect, test, vi } from 'vitest';
import { ActionsContext, type Actions } from '../../src/actions';
import { buildTree, matchSet } from '../../src/panels/Hierarchy';
import { Inspector } from '../../src/panels/Inspector';
import { useSceneStore, type EntityDoc } from '../../src/store/sceneStore';
import { useSimStore } from '../../src/store/simStore';
import type { SimStatus } from '../../src/net/protocol.gen';

const ent = (id: number, name: string, parent: number | null = null, components: Record<string, unknown> = {}): EntityDoc => ({
  id, name, parent, visible: true, transform: { position: [1, 2, 3], rotation: [0, 0, 0, 1], scale: [1, 1, 1] }, components,
});

test('木構造と検索 (合うものの祖先も残す)', () => {
  const es = [ent(1, '机'), ent(2, '脚', 1), ent(3, '椅子'), ent(4, '脚', 3), ent(5, '天板', 1)];
  const roots = buildTree(es);
  expect(roots.map((n) => n.e.id)).toEqual([1, 3]);
  expect(roots[0].children.map((n) => n.e.id)).toEqual([2, 5]);
  expect([...matchSet(es, '天板')!].sort()).toEqual([1, 5]);
  expect(matchSet(es, '  ')).toBeNull();
});

test('V03-5: スキーマから欄を作り、確定した値を編集として送る (範囲に収める、空欄は自動)', () => {
  const edit = vi.fn();
  const actions = { edit } as unknown as Actions;
  useSimStore.getState().setStatus({ status: 'ready' } as SimStatus);
  useSceneStore.getState().setSchemas({
    components: [
      {
        name: 'PhysicalMaterial', displayName: '物性値', defaultValue: { density: 1000 },
        fields: [
          { key: 'density', displayName: '密度', kind: 'number', unit: 'kg/m³', min: 0, max: null, default: 1000, enumValues: null, description: null },
          { key: 'mass', displayName: '質量', kind: 'number', unit: 'kg', min: 0, max: null, default: null, enumValues: null, description: null },
          { key: 'restitution', displayName: '反発係数', kind: 'number', unit: null, min: 0, max: 1, default: 0.5, enumValues: null, description: null },
          { key: 'fixed', displayName: '固定', kind: 'boolean', unit: null, min: null, max: null, default: false, enumValues: null, description: null },
        ],
      },
    ],
    materialPresets: [{ key: 'iron', displayName: '鉄', baseColor: [0.5, 0.5, 0.5], physical: { density: 7870 }, note: '' }],
    presetSource: '出典',
  });
  useSceneStore.getState().setState({
    scene: { entities: [ent(7, '球', null, { PhysicalMaterial: { density: 1000, mass: 3, restitution: 0.5 }, Custom: { a: 1 } })] },
    version: 1, canUndo: false, canRedo: false, undoLabel: null, redoLabel: null, dirty: false, created: [7], path: null, name: null,
  });
  render(
    <ActionsContext.Provider value={actions}>
      <Inspector />
    </ActionsContext.Provider>,
  );
  expect(screen.getByText('[kg/m³]')).toBeTruthy();
  expect(screen.getByText('このコンポーネントの欄の定義がありません (読むだけ)')).toBeTruthy();

  const density = screen.getByLabelText('密度') as HTMLInputElement;
  fireEvent.change(density, { target: { value: '2500' } });
  fireEvent.blur(density);
  expect(edit).toHaveBeenLastCalledWith(
    [{ op: 'setComponent', entity: 7, component: 'PhysicalMaterial', value: { density: 2500, mass: 3, restitution: 0.5 } }],
    '物性値: 密度',
  );
  const rest = screen.getByLabelText('反発係数') as HTMLInputElement;
  fireEvent.change(rest, { target: { value: '3' } });
  fireEvent.blur(rest);
  expect(edit.mock.lastCall![0][0].value.restitution).toBe(1);
  const mass = screen.getByLabelText('質量') as HTMLInputElement;
  fireEvent.change(mass, { target: { value: '' } });
  fireEvent.blur(mass);
  expect('mass' in edit.mock.lastCall![0][0].value).toBe(false);
  fireEvent.click(screen.getByLabelText('固定'));
  expect(edit.mock.lastCall![0][0].value.fixed).toBe(true);

  // 位置
  fireEvent.change(screen.getByLabelText('位置 X'), { target: { value: '-4.5' } });
  fireEvent.blur(screen.getByLabelText('位置 X'));
  expect(edit).toHaveBeenLastCalledWith([{ op: 'setTransform', entity: 7, position: [-4.5, 2, 3] }], '位置');

  // プリセット
  fireEvent.change(screen.getByLabelText('プリセット'), { target: { value: 'iron' } });
  expect(edit.mock.lastCall![0][0].value.density).toBe(7870);

  act(() => useSceneStore.getState().select([]));
  expect(screen.getByText('物体を選ぶと、ここに設定が表示されます')).toBeTruthy();
});
