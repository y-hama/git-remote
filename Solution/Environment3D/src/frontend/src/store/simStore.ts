import { create } from 'zustand';
import type { ConnectionState } from '../net/connection';
import type { SessionWelcome, SimStatus } from '../net/protocol.gen';

/** サーバから来たシミュレーションの状態。 */
export interface SimStore {
  connection: ConnectionState;
  welcome: SessionWelcome | null;
  status: SimStatus | null;
  lastError: string | null;
  setConnection: (c: ConnectionState) => void;
  setWelcome: (w: SessionWelcome) => void;
  setStatus: (s: SimStatus) => void;
  setError: (e: string | null) => void;
}

export const useSimStore = create<SimStore>((set) => ({
  connection: 'closed',
  welcome: null,
  status: null,
  lastError: null,
  setConnection: (connection) => set({ connection }),
  setWelcome: (welcome) => set({ welcome }),
  setStatus: (status) => set({ status }),
  setError: (lastError) => set({ lastError }),
}));
