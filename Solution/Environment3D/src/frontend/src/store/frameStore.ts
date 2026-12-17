import { create } from 'zustand';

/** 表示中のフレームの情報 (統計表示・テスト用)。更新は 1 秒に数回に間引く。 */
export interface FrameStore {
  sequence: number;
  width: number;
  height: number;
  renderMs: number;
  displayFps: number;
  /** 送り出しから表示までの遅延 (ミリ秒)。 */
  latencyMs: number;
  /** 画像の中央の画素 (RGB)。表示確認のテスト用。 */
  centerSample: [number, number, number] | null;
  set: (p: Partial<Omit<FrameStore, 'set'>>) => void;
}

export const useFrameStore = create<FrameStore>((set) => ({
  sequence: 0,
  width: 0,
  height: 0,
  renderMs: 0,
  displayFps: 0,
  latencyMs: 0,
  centerSample: null,
  set: (p) => set(p),
}));
