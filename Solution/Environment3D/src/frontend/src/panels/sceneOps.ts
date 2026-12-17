import type { Actions } from '../actions';
import type { ComponentSchemaInfo } from '../net/protocol.gen';
import { useSceneStore } from '../store/sceneStore';

export const SHAPE_KINDS = ['sphere', 'box', 'cylinder', 'capsule', 'plane'] as const;
export const LIGHT_KINDS = ['directional', 'point', 'spot', 'sphere'] as const;

/** コンポーネントではないスキーマ (シーンの描画設定)。 */
export const RENDER_SCHEMA = 'Render';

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

/** 光源を作る。平行光源以外は少し上 (高さ 3m) に置く。向きは局所 -Y (回転なしで真下)。 */
export function createLight(actions: Actions, kind: string, name: string, parent: number | null = null) {
  const { schemas } = useSceneStore.getState();
  const components: Record<string, unknown> = { Light: { ...defaultOf(schemas, 'Light'), kind } };
  const transform = { position: [0, 3, 0], rotation: [0, 0, 0, 1], scale: [1, 1, 1] };
  if (kind === 'sphere') (components.Light as Record<string, unknown>).radius = 0.2;
  actions.edit([{ op: 'add', parent, value: { name, transform, components } }], `作成: ${name}`);
}

/**
 * よく使う物体のひな形 (設計 04 §4.1)。どれも普通の物体で、特別な扱いはない。
 * 天球: 無限遠の球の内側を星空で光らせる (反射しない黒い面)。地面: 固定した大きな箱 (上面が y = 0)。
 */
export const PRESET_KINDS = ['sky', 'ground'] as const;

export function createPreset(actions: Actions, kind: (typeof PRESET_KINDS)[number], name: string, parent: number | null = null) {
  const { schemas } = useSceneStore.getState();
  let components: Record<string, unknown>;
  let transform = { position: [0, 0, 0], rotation: [0, 0, 0, 1], scale: [1, 1, 1] };
  if (kind === 'sky') {
    components = {
      Shape: { ...defaultOf(schemas, 'Shape'), kind: 'sphere', radius: 1000, interior: 'surface', atInfinity: true },
      Material: { ...defaultOf(schemas, 'Material'), baseColor: [0, 0, 0], metallic: 1, sides: 'both' },
      Emission: { ...defaultOf(schemas, 'Emission'), pattern: 'stars', radiance: 1, side: 'back' },
    };
  } else {
    components = {
      Shape: { ...defaultOf(schemas, 'Shape'), kind: 'box', halfExtents: [25, 0.5, 25] },
      Material: defaultOf(schemas, 'Material'),
      PhysicalMaterial: { ...defaultOf(schemas, 'PhysicalMaterial'), fixed: true },
    };
    transform = { ...transform, position: [0, -0.5, 0] };
  }
  actions.edit([{ op: 'add', parent, value: { name, transform, components } }], `作成: ${name}`);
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
