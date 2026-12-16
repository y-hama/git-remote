import { create } from 'zustand';
import type { SceneState } from '../net/protocol.gen';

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
  /** 選択中のエンティティ (S03-T04 で使う)。 */
  selection: number[];
  setState: (s: SceneState) => void;
  select: (ids: number[]) => void;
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
}));
