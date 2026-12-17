import { createContext, useContext } from 'react';
import { t } from './i18n';
import type { Connection } from './net/connection';
import { useSimStore } from './store/simStore';
import type { CameraMessage, ExportStart, SceneEditOp, ScenePick, SequenceStart, SimDrag } from './net/protocol.gen';

/** パネルからの操作。パネルは WebSocket を直接呼ばずにこれを使う (テストで差し替える)。 */
export interface Actions {
  play(): void;
  pause(): void;
  step(count?: number): void;
  reset(): void;
  setTimeScale(scale: number): void;
  setCamera(c: CameraMessage): void;
  setResolution(width: number, height: number): void;
  /** シーンの編集 (複数の操作は 1 回の元に戻すでまとめて戻る)。 */
  edit(ops: SceneEditOp[], label?: string): void;
  undo(): void;
  redo(): void;
  /** 画面の点で物体を選ぶ (答えは scene.picked)。 */
  pick(p: ScenePick): void;
  /** 実行中の物体を引っ張る (Shift + 左ドラッグ、設計 05 §3.4)。 */
  drag(p: SimDrag): void;
  /** 物理量の色分け表示を切り替える (null で通常の表示)。 */
  setQuantity(quantity: string | null): void;
  /** シーンファイル (設計 03 §7)。未保存の確認は呼ぶ側 (confirmDiscard) で行う。 */
  newScene(): void;
  openScene(path: string): void;
  /** path を省くと今のファイルへ。 */
  saveScene(path?: string): void;
  listScenes(): void;
  /** ホストの標準ダイアログ (Windows ホストのみ)。 */
  openDialog(): void;
  saveAsDialog(): void;
  /** 高解像度出力 (一時停止中のみ。設計 04 §7)。 */
  exportStart(p: ExportStart): void;
  exportCancel(): void;
  /** 連番画像 (設計 04 §8)。 */
  sequenceStart(p: SequenceStart): void;
  sequenceStop(): void;
  /** スナップショット (設計 06 §6.2)。読み込みは一時停止中のみ。 */
  snapshotSave(): void;
  snapshotList(): void;
  snapshotLoad(name: string): void;
  /** CSV の記録 (設計 06 §6.1)。 */
  csvStart(everySteps: number): void;
  csvStop(): void;
  recomputeEstimate(timeFactor: number, spaceFactor: number): void;
  recomputeStart(timeFactor: number, spaceFactor: number, tolerance: number): void;
  recomputeCancel(): void;
  recomputeView(result: boolean): void;
}

/**
 * 一時停止中の編集はシーンを書き換えて時刻 0 に戻るので確認する (設計 03 §5)。
 * 実行中はサーバが拒否する。
 */
export function confirmEditIfPaused(confirm: (msg: string) => boolean = (m) => window.confirm(m)): boolean {
  return useSimStore.getState().status?.status !== 'paused' || confirm(t('edit.confirmPaused'));
}

/** 未保存の変更があれば、捨ててよいか確認する。 */
export function confirmDiscard(isDirty: boolean, confirm: (msg: string) => boolean = (m) => window.confirm(m)): boolean {
  return !isDirty || confirm(t('file.confirmDiscard'));
}

export function connectionActions(conn: Connection): Actions {
  return {
    play: () => conn.send('sim.play', {}),
    pause: () => conn.send('sim.pause', {}),
    step: (count = 1) => conn.send('sim.step', { count }),
    reset: () => conn.send('sim.reset', {}),
    setTimeScale: (scale) => conn.send('sim.setTimeScale', { scale }),
    setCamera: (c) => conn.send('camera.set', c),
    setResolution: (width, height) => conn.send('render.setResolution', { width, height }),
    edit: (ops, label) => {
      if (confirmEditIfPaused()) conn.send('scene.edit', { ops, label: label ?? null });
    },
    undo: () => {
      if (confirmEditIfPaused()) conn.send('scene.undo', {});
    },
    redo: () => {
      if (confirmEditIfPaused()) conn.send('scene.redo', {});
    },
    pick: (p) => conn.send('scene.pick', p),
    drag: (p) => conn.send('sim.drag', p),
    setQuantity: (quantity) => conn.send('view.setQuantity', { quantity, max: null }),
    newScene: () => conn.send('scene.new', {}),
    openScene: (path) => conn.send('scene.open', { path }),
    saveScene: (path) => conn.send('scene.save', { path: path ?? null }),
    listScenes: () => conn.send('scene.list', {}),
    openDialog: () => conn.send('scene.openDialog', {}),
    saveAsDialog: () => conn.send('scene.saveAsDialog', {}),
    exportStart: (p) => {
      useSimStore.getState().setExportStatus(null);
      conn.send('export.start', p);
    },
    exportCancel: () => conn.send('export.cancel', {}),
    sequenceStart: (p) => {
      useSimStore.getState().setSequenceStatus(null);
      conn.send('sequence.start', p);
    },
    sequenceStop: () => conn.send('sequence.stop', {}),
    snapshotSave: () => conn.send('sim.snapshotSave', {}),
    snapshotList: () => conn.send('sim.snapshotList', {}),
    snapshotLoad: (name) => conn.send('sim.snapshotLoad', { name }),
    csvStart: (everySteps) => conn.send('sim.csvStart', { everySteps }),
    csvStop: () => conn.send('sim.csvStop', {}),
    recomputeEstimate: (timeFactor, spaceFactor) => conn.send('sim.recomputeEstimate', { timeFactor, spaceFactor }),
    recomputeStart: (timeFactor, spaceFactor, tolerance) => conn.send('sim.recomputeStart', { timeFactor, spaceFactor, tolerance }),
    recomputeCancel: () => conn.send('sim.recomputeCancel', {}),
    recomputeView: (result) => conn.send('sim.recomputeView', { result }),
  };
}

const noop: Actions = {
  play() {}, pause() {}, step() {}, reset() {}, setTimeScale() {}, setCamera() {}, setResolution() {},
  edit() {}, undo() {}, redo() {}, pick() {}, drag() {}, setQuantity() {},
  newScene() {}, openScene() {}, saveScene() {}, listScenes() {}, openDialog() {}, saveAsDialog() {}, exportStart() {}, exportCancel() {}, sequenceStart() {}, sequenceStop() {},
  snapshotSave() {}, snapshotList() {}, snapshotLoad() {}, csvStart() {}, csvStop() {}, recomputeEstimate() {}, recomputeStart() {}, recomputeCancel() {}, recomputeView() {},
};
export const ActionsContext = createContext<Actions>(noop);
export const useActions = () => useContext(ActionsContext);
