import { create } from 'zustand';
import type { DiagEvent, InvariantSeries } from '../net/protocol.gen';

const MAX_EVENTS = 500;

/** 監視・近似・エラーの通知と監視量の時系列。 */
export interface DiagStore {
  events: DiagEvent[];
  series: InvariantSeries[];
  addEvent: (e: DiagEvent) => void;
  setSeries: (s: InvariantSeries[]) => void;
  clear: () => void;
}

export const useDiagStore = create<DiagStore>((set) => ({
  events: [],
  series: [],
  addEvent: (e) => set((s) => ({ events: [...s.events.slice(-(MAX_EVENTS - 1)), e] })),
  setSeries: (series) => set({ series }),
  clear: () => set({ events: [], series: [] }),
}));
