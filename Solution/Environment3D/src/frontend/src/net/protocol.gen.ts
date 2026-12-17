// このファイルは Env3D.Protocol.TsGen が生成します。手で編集しないでください。
/* eslint-disable */

export const PROTOCOL_VERSION = 1;

export interface Envelope<T = unknown> {
  v: number;
  type: string;
  id: string | null;
  payload: T;
}

export interface Ack {
  requestType: string;
}

export interface ApproximationInfo {
  key: string;
  owner: string;
  displayName: string;
  description: string;
  validityText: string;
  inRange: boolean;
  reason: string | null;
}

export interface CameraMessage {
  position: number[];
  rotation: number[];
  fovYDeg: number;
  pivotDistance: number;
}

export interface ComponentSchemaInfo {
  name: string;
  displayName: string;
  fields: FieldInfo[];
  defaultValue: unknown;
}

export interface DiagApproximations {
  items: ApproximationInfo[];
}

export interface DiagEvent {
  severity: SeverityKind;
  source: string;
  message: string;
  entityIds: number[];
  step: number;
}

export interface DiagSeries {
  series: InvariantSeries[];
  noticeThreshold: number;
  warningThreshold: number;
}

export interface Empty {
}

export interface ErrorMessage {
  code: string;
  message: string;
}

export interface ExportCancel {
}

export interface ExportStart {
  width: number;
  height: number;
  samplesPerPixel?: number;
  maxBounces?: number;
  png16?: boolean;
}

export interface ExportStatus {
  state: string;
  fraction: number;
  remainingSeconds: number | null;
  path: string | null;
  error: string | null;
  width: number;
  height: number;
}

export interface FieldInfo {
  key: string;
  displayName: string;
  kind: FieldKind;
  unit: string | null;
  min: number | null;
  max: number | null;
  default: unknown | null;
  enumValues: string[] | null;
  description: string | null;
}

export type FieldKind = "number" | "integer" | "boolean" | "text" | "vector3" | "color" | "enum" | "reference";

export interface FrameDone {
  plane: number;
  generation: number;
}

export interface FrameReady {
  plane: number;
  sequence: number;
  generation: number;
}

export type FrameTransport = "shared" | "webSocket";

export interface InvariantSeries {
  key: string;
  displayName: string;
  baseline: number;
  lastValue: number;
  maxError: number;
  points: SeriesPoint[];
  applicable: boolean;
}

export interface MaterialPresetInfo {
  key: string;
  displayName: string;
  baseColor: number[];
  physical: unknown;
  note: string;
}

export interface ModuleInfo {
  id: string;
  displayName: string;
}

export interface QuantityChoice {
  key: string;
  displayName: string;
  unit: string;
}

export interface RecomputeSummary {
  timeFactor: number;
  spaceFactor: number;
  targetTime: number;
  steps: number;
  maxPositionDiff: number;
  maxVelocityDiff: number;
  systemSize: number;
  relativeDiff: number;
  tolerance: number;
  warning: boolean;
  worstName: string | null;
  compared: number;
  elapsedSeconds: number;
}

export interface RenderSetResolution {
  width: number;
  height: number;
}

export interface SceneEditOp {
  op: string;
  entity?: number;
  parent?: number | null;
  name?: string | null;
  visible?: boolean | null;
  position?: number[] | null;
  rotation?: number[] | null;
  scale?: number[] | null;
  component?: string | null;
  value?: unknown | null;
  index?: number | null;
  keepWorld?: boolean;
}

export interface SceneEditRequest {
  ops: SceneEditOp[];
  label?: string | null;
}

export interface SceneFileInfo {
  path: string;
  name: string;
  sample: boolean;
}

export interface SceneFileList {
  root: string;
  files: SceneFileInfo[];
}

export interface SceneOpen {
  path: string;
}

export interface ScenePick {
  position: number[];
  rotation: number[];
  fovYDeg: number;
  aspect: number;
  u: number;
  v: number;
  additive: boolean;
}

export interface ScenePicked {
  entity: number | null;
  point: number[] | null;
  additive: boolean;
}

export interface SceneSave {
  path?: string | null;
}

export interface SceneSchemas {
  components: ComponentSchemaInfo[];
  materialPresets: MaterialPresetInfo[];
  presetSource: string;
}

export interface SceneState {
  scene: unknown;
  version: number;
  canUndo: boolean;
  canRedo: boolean;
  undoLabel: string | null;
  redoLabel: string | null;
  dirty: boolean;
  created: number[];
  path: string | null;
  name: string | null;
}

export interface SequenceStart {
  mode: string;
  every?: number;
  frames?: number;
  width?: number;
  height?: number;
  samplesPerPixel?: number;
  maxBounces?: number;
  png16?: boolean;
}

export interface SequenceStatus {
  state: string;
  mode: string;
  saved: number;
  total: number;
  folder: string | null;
  step: number;
  fraction: number;
  error: string | null;
}

export interface SequenceStop {
}

export interface SeriesPoint {
  step: number;
  error: number;
}

export interface SessionHello {
  clientVersion: string;
  preferredTransport: FrameTransport;
}

export interface SessionWelcome {
  serverVersion: string;
  protocolVersion: number;
  deviceKind: string;
  deviceName: string;
  modules: ModuleInfo[];
  transports: FrameTransport[];
  nativeFileDialogs: boolean;
}

export type SeverityKind = "info" | "notice" | "warning" | "error";

export interface SimCsvStart {
  everySteps?: number;
}

export interface SimCsvStatus {
  recording: boolean;
  path: string | null;
  rows: number;
}

export interface SimDrag {
  phase: string;
  position: number[];
  rotation: number[];
  fovYDeg: number;
  aspect: number;
  u: number;
  v: number;
}

export interface SimRecomputeEstimate {
  timeFactor: number;
  spaceFactor: number;
}

export interface SimRecomputeStart {
  timeFactor?: number;
  spaceFactor?: number;
  tolerance?: number;
}

export interface SimRecomputeStatus {
  state: string;
  fraction: number;
  elapsedSeconds: number | null;
  remainingSeconds: number | null;
  estimateSeconds: number | null;
  targetStep: number;
  targetTime: number;
  result: RecomputeSummary | null;
  error: string | null;
  viewingResult: boolean;
}

export interface SimRecomputeView {
  result: boolean;
}

export interface SimSetTimeScale {
  scale: number;
}

export interface SimSnapshotLoad {
  name: string;
}

export interface SimSnapshots {
  folder: string;
  files: string[];
}

export interface SimStatus {
  status: SimStatusKind;
  step: number;
  time: number;
  requestedTimeScale: number;
  effectiveTimeScale: number;
  tooHeavy: boolean;
  physicsStepsPerSecond: number;
  renderFps: number;
  faultMessage: string | null;
  physicsFrameMs: number;
}

export type SimStatusKind = "empty" | "ready" | "running" | "paused" | "faulted" | "exporting" | "recomputing";

export interface SimStep {
  count: number;
}

export interface ViewQuantity {
  available: QuantityChoice[];
  current: string | null;
  max: number | null;
  unit: string | null;
  displayName: string | null;
}

export interface ViewSetQuantity {
  quantity: string | null;
  max: number | null;
}

export interface ToServerMessages {
  "camera.set": CameraMessage;
  "export.cancel": ExportCancel;
  "export.start": ExportStart;
  "frame.done": FrameDone;
  "render.setResolution": RenderSetResolution;
  "scene.edit": SceneEditRequest;
  "scene.list": Empty;
  "scene.new": Empty;
  "scene.open": SceneOpen;
  "scene.openDialog": Empty;
  "scene.pick": ScenePick;
  "scene.redo": Empty;
  "scene.save": SceneSave;
  "scene.saveAsDialog": Empty;
  "scene.undo": Empty;
  "sequence.start": SequenceStart;
  "sequence.stop": SequenceStop;
  "session.hello": SessionHello;
  "sim.csvStart": SimCsvStart;
  "sim.csvStop": Empty;
  "sim.drag": SimDrag;
  "sim.pause": Empty;
  "sim.play": Empty;
  "sim.recomputeCancel": Empty;
  "sim.recomputeEstimate": SimRecomputeEstimate;
  "sim.recomputeStart": SimRecomputeStart;
  "sim.recomputeView": SimRecomputeView;
  "sim.reset": Empty;
  "sim.setTimeScale": SimSetTimeScale;
  "sim.snapshotList": Empty;
  "sim.snapshotLoad": SimSnapshotLoad;
  "sim.snapshotSave": Empty;
  "sim.step": SimStep;
  "view.setQuantity": ViewSetQuantity;
}

export interface ToClientMessages {
  "ack": Ack;
  "camera.state": CameraMessage;
  "diag.approximations": DiagApproximations;
  "diag.event": DiagEvent;
  "diag.series": DiagSeries;
  "error": ErrorMessage;
  "export.status": ExportStatus;
  "frame.ready": FrameReady;
  "scene.files": SceneFileList;
  "scene.picked": ScenePicked;
  "scene.schemas": SceneSchemas;
  "scene.state": SceneState;
  "sequence.status": SequenceStatus;
  "session.welcome": SessionWelcome;
  "sim.csv": SimCsvStatus;
  "sim.recompute": SimRecomputeStatus;
  "sim.snapshots": SimSnapshots;
  "sim.status": SimStatus;
  "view.quantity": ViewQuantity;
}

export type ToServerType = keyof ToServerMessages;
export type ToClientType = keyof ToClientMessages;
