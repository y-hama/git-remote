import { create } from 'zustand';
import type { ApproximationInfo, DiagEvent, InvariantSeries } from '../net/protocol.gen';

const MAX_EVENTS = 500;

/** 監視・近似・エラーの通知、監視量の時系列、使用中の近似。 */
export interface DiagStore {
  events: DiagEvent[];
  series: InvariantSeries[];
  noticeThreshold: number;
  warningThreshold: number;
  approximations: ApproximationInfo[];
  addEvent: (e: DiagEvent) => void;
  setSeries: (s: InvariantSeries[], notice: number, warning: number) => void;
  setApproximations: (a: ApproximationInfo[]) => void;
  clear: () => void;
}

export const useDiagStore = create<DiagStore>((set) => ({
  events: [],
  series: [],
  noticeThreshold: 1e-6,
  warningThreshold: 1e-3,
  approximations: [],
  addEvent: (e) => set((s) => ({ events: [...s.events.slice(-(MAX_EVENTS - 1)), e] })),
  setSeries: (series, noticeThreshold, warningThreshold) => set({ series, noticeThreshold, warningThreshold }),
  setApproximations: (approximations) => set({ approximations }),
  clear: () => set({ events: [], series: [] }),
}));
