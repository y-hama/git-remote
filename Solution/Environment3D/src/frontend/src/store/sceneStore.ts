import { create } from 'zustand';
import type { ComponentSchemaInfo, MaterialPresetInfo, SceneSchemas, SceneState } from '../net/protocol.gen';

/** シーンのエンティティ (サーバの JSON のうちフロントが使う部分)。 */
export interface EntityDoc {
  id: number;
  name: string;
  parent?: number | null;
  visible: boolean;
  transform: { position: number[]; rotation: number[]; scale: number[] };
  components: Record<string, unknown>;
}

export interface SceneDoc {
  entities: EntityDoc[];
  [key: string]: unknown;
}

/** サーバから来たシーンと編集履歴の状態 (scene.state)。 */
export interface SceneStore {
  scene: SceneDoc | null;
  version: number;
  canUndo: boolean;
  canRedo: boolean;
  undoLabel: string | null;
  redoLabel: string | null;
  dirty: boolean;
  /** 選択中のエンティティ。最後のものが主 (ギズモと Inspector の対象)。 */
  selection: number[];
  /** コピーしたエンティティ (貼り付けは複製として行う)。 */
  clipboard: number[];
  schemas: ComponentSchemaInfo[];
  presets: MaterialPresetInfo[];
  presetSource: string;
  setSchemas: (s: SceneSchemas) => void;
  setClipboard: (ids: number[]) => void;
  setState: (s: SceneState) => void;
  select: (ids: number[]) => void;
  /** 選択の結果 (Ctrl なら追加/解除、何もない所なら解除)。 */
  applyPick: (entity: number | null, additive: boolean) => void;
}

export const useSceneStore = create<SceneStore>((set, get) => ({
  scene: null,
  version: 0,
  canUndo: false,
  canRedo: false,
  undoLabel: null,
  redoLabel: null,
  dirty: false,
  selection: [],
  clipboard: [],
  schemas: [],
  presets: [],
  presetSource: '',
  setSchemas: (s) => set({ schemas: s.components, presets: s.materialPresets, presetSource: s.presetSource }),
  setClipboard: (clipboard) => set({ clipboard }),
  setState: (s) => {
    const scene = s.scene as SceneDoc;
    const exists = new Set(scene.entities.map((e) => e.id));
    // 作られたものがあれば選択し、消えたものは選択から外す
    const selection = s.created.length > 0 ? s.created : get().selection.filter((id) => exists.has(id));
    set({
      scene,
      version: s.version,
      canUndo: s.canUndo,
      canRedo: s.canRedo,
      undoLabel: s.undoLabel,
      redoLabel: s.redoLabel,
      dirty: s.dirty,
      selection,
    });
  },
  select: (selection) => set({ selection }),
  applyPick: (entity, additive) => {
    const cur = get().selection;
    if (entity === null) set({ selection: additive ? cur : [] });
    else if (!additive) set({ selection: [entity] });
    else set({ selection: cur.includes(entity) ? cur.filter((x) => x !== entity) : [...cur, entity] });
  },
}));
