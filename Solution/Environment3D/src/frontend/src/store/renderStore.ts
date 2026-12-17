import { create } from 'zustand';
import type { ResolutionMode } from '../viewport/resolution';

/** 描画設定 (フロント側)。 */
export interface RenderStore {
  mode: ResolutionMode;
  /** 自動モードで負荷のために倍率を下げているときの倍率 (下げていなければ null)。 */
  autoReducedTo: number | null;
  setMode: (m: ResolutionMode) => void;
  setAutoReducedTo: (s: number | null) => void;
}

const KEY = 'env3d.resolutionMode';
const saved = (() => {
  try {
    const v = localStorage.getItem(KEY);
    return v === null ? 'auto' : v === 'auto' ? 'auto' : (Number(v) as ResolutionMode);
  } catch {
    return 'auto';
  }
})();

export const useRenderStore = create<RenderStore>((set) => ({
  mode: saved,
  autoReducedTo: null,
  setMode: (mode) => {
    try {
      localStorage.setItem(KEY, String(mode));
    } catch {
      /* 保存できなくても動作は続ける */
    }
    set({ mode, autoReducedTo: null });
  },
  setAutoReducedTo: (autoReducedTo) => set({ autoReducedTo }),
}));
