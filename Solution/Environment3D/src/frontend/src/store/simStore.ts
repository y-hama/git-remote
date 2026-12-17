import { create } from 'zustand';
import type { ConnectionState } from '../net/connection';
import type { CameraMessage, ExportStatus, SequenceStatus, FrameTransport, SessionWelcome, SimCsvStatus, SimRecomputeStatus, SimSnapshots, SimStatus, ViewQuantity } from '../net/protocol.gen';

/** サーバから来たシミュレーションの状態。 */
export interface SimStore {
  connection: ConnectionState;
  welcome: SessionWelcome | null;
  status: SimStatus | null;
  lastError: string | null;
  /** サーバから来たカメラ (接続時など)。操作中のカメラは CameraController が持つ。 */
  serverCamera: CameraMessage | null;
  /** 使っているフレームの転送路。 */
  transport: FrameTransport;
  /** 高解像度出力の進み具合 (設計 04 §7)。 */
  exportStatus: ExportStatus | null;
  setExportStatus: (s: ExportStatus | null) => void;
  /** 連番画像の進み具合 (設計 04 §8)。 */
  sequenceStatus: SequenceStatus | null;
  setSequenceStatus: (s: SequenceStatus | null) => void;
  /** 保存したスナップショットの一覧 (設計 06 §6.2)。 */
  snapshots: SimSnapshots | null;
  setSnapshots: (s: SimSnapshots) => void;
  /** CSV の記録の状態 (設計 06 §6.1)。 */
  csvStatus: SimCsvStatus | null;
  recompute: SimRecomputeStatus | null;
  setRecompute: (s: SimRecomputeStatus) => void;
  setCsvStatus: (s: SimCsvStatus) => void;
  /** 物理量の色分け表示 (選べる量と、今の色分けの凡例。設計 05 §4)。 */
  quantity: ViewQuantity | null;
  setQuantity: (q: ViewQuantity) => void;
  setTransport: (t: FrameTransport) => void;
  setServerCamera: (c: CameraMessage) => void;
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
  serverCamera: null,
  transport: 'webSocket',
  exportStatus: null,
  setExportStatus: (exportStatus) => set({ exportStatus }),
  sequenceStatus: null,
  setSequenceStatus: (sequenceStatus) => set({ sequenceStatus }),
  snapshots: null,
  setSnapshots: (snapshots) => set({ snapshots }),
  csvStatus: null,
  setCsvStatus: (csvStatus) => set({ csvStatus }),
  recompute: null,
  setRecompute: (recompute) => set({ recompute }),
  quantity: null,
  setQuantity: (quantity) => set({ quantity }),
  setTransport: (transport) => set({ transport }),
  setServerCamera: (serverCamera) => set({ serverCamera }),
  setConnection: (connection) => set({ connection }),
  setWelcome: (welcome) => set({ welcome }),
  setStatus: (status) => set({ status }),
  setError: (lastError) => set({ lastError }),
}));
