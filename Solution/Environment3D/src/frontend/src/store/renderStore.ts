import { create } from 'zustand';
import { RESOLUTION_MODES, type ResolutionMode } from '../viewport/resolution';

/** 描画設定 (フロント側)。 */
export interface RenderStore {
  mode: ResolutionMode;
  /** 自動モードで負荷のために倍率を下げているときの倍率 (下げていなければ null)。 */
  autoReducedTo: number | null;
  setMode: (m: ResolutionMode) => void;
  setAutoReducedTo: (s: number | null) => void;
}

/** 既定の解像度は 100% (自動は負荷で画質が変わるため、選んだときだけ)。 */
export const DEFAULT_MODE: ResolutionMode = 1;
const KEY = 'env3d.resolutionMode';
const saved = (() => {
  try {
    const v = localStorage.getItem(KEY);
    return v === 'auto' ? 'auto' : RESOLUTION_MODES.includes(Number(v) as ResolutionMode) ? (Number(v) as ResolutionMode) : DEFAULT_MODE;
  } catch {
    return DEFAULT_MODE;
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
