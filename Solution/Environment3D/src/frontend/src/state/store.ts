import { create } from 'zustand';
import type { Connection, ConnectionState } from '../net/connection';
import type { DiagEvent, SessionWelcome, SimStatus } from '../net/protocol.gen';

export interface AppState {
  connection: ConnectionState;
  welcome: SessionWelcome | null;
  status: SimStatus | null;
  diagnostics: DiagEvent[];
  lastError: string | null;
  setConnection: (c: ConnectionState) => void;
  setWelcome: (w: SessionWelcome) => void;
  setStatus: (s: SimStatus) => void;
  addDiagnostic: (d: DiagEvent) => void;
  setError: (e: string | null) => void;
}

const MAX_DIAG = 200;

export const useAppStore = create<AppState>((set) => ({
  connection: 'closed',
  welcome: null,
  status: null,
  diagnostics: [],
  lastError: null,
  setConnection: (connection) => set({ connection }),
  setWelcome: (welcome) => set({ welcome }),
  setStatus: (status) => set({ status }),
  addDiagnostic: (d) => set((s) => ({ diagnostics: [...s.diagnostics.slice(-(MAX_DIAG - 1)), d] })),
  setError: (lastError) => set({ lastError }),
}));

/** 接続のイベントをストアにつなぐ。解除関数を返す。 */
export function bindConnection(conn: Connection): () => void {
  const st = useAppStore.getState();
  const offs = [
    conn.onState((c) => st.setConnection(c)),
    conn.on('session.welcome', (w) => st.setWelcome(w)),
    conn.on('sim.status', (s) => st.setStatus(s)),
    conn.on('diag.event', (d) => st.addDiagnostic(d)),
    conn.on('error', (e) => st.setError(e.message)),
    conn.on('ack', () => st.setError(null)),
  ];
  return () => offs.forEach((o) => o());
}
