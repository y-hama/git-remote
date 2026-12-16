import type { Actions } from '../actions';
import type { ComponentSchemaInfo } from '../net/protocol.gen';
import { useSceneStore } from '../store/sceneStore';

export const SHAPE_KINDS = ['sphere', 'box', 'cylinder', 'capsule', 'plane'] as const;

/** スキーマの既定値 (なければ空)。 */
export function defaultOf(schemas: ComponentSchemaInfo[], name: string): Record<string, unknown> {
  return { ...((schemas.find((s) => s.name === name)?.defaultValue as Record<string, unknown> | undefined) ?? {}) };
}

/** 形状を作る (見た目と物性値は既定値)。 */
export function createShape(actions: Actions, kind: string, name: string, parent: number | null = null) {
  const { schemas } = useSceneStore.getState();
  const components: Record<string, unknown> = {
    Shape: { ...defaultOf(schemas, 'Shape'), kind },
    Material: defaultOf(schemas, 'Material'),
    PhysicalMaterial: { ...defaultOf(schemas, 'PhysicalMaterial'), fixed: kind === 'plane' },
  };
  actions.edit([{ op: 'add', parent, value: { name, components } }], `作成: ${name}`);
}

/** 選択中のものと、その祖先が選択されていないものだけ (子孫ごと扱う操作で重複させない)。 */
export function topLevelSelection(): number[] {
  const { scene, selection } = useSceneStore.getState();
  if (!scene) return [];
  const sel = new Set(selection);
  const byId = new Map(scene.entities.map((e) => [e.id, e]));
  return selection.filter((id) => {
    let p = byId.get(id)?.parent;
    const seen = new Set<number>();
    while (p != null && !seen.has(p)) {
      if (sel.has(p)) return false;
      seen.add(p);
      p = byId.get(p)?.parent;
    }
    return byId.has(id);
  });
}

export function removeSelected(actions: Actions) {
  const ids = topLevelSelection();
  if (ids.length) actions.edit(ids.map((entity) => ({ op: 'remove', entity })), `削除: ${ids.length} 件`);
}

export function duplicate(actions: Actions, ids: number[]) {
  const { scene } = useSceneStore.getState();
  const exist = ids.filter((id) => scene?.entities.some((e) => e.id === id));
  if (exist.length) actions.edit(exist.map((entity) => ({ op: 'duplicate', entity })), `複製: ${exist.length} 件`);
}
