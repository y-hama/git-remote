import { createContext, useContext } from 'react';
import { t } from './i18n';
import type { Connection } from './net/connection';
import { useSimStore } from './store/simStore';
import type { CameraMessage, SceneEditOp, ScenePick } from './net/protocol.gen';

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
}

/**
 * 一時停止中の編集はシーンを書き換えて時刻 0 に戻るので確認する (設計 03 §5)。
 * 実行中はサーバが拒否する。
 */
export function confirmEditIfPaused(confirm: (msg: string) => boolean = (m) => window.confirm(m)): boolean {
  return useSimStore.getState().status?.status !== 'paused' || confirm(t('edit.confirmPaused'));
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
  };
}

const noop: Actions = {
  play() {}, pause() {}, step() {}, reset() {}, setTimeScale() {}, setCamera() {}, setResolution() {},
  edit() {}, undo() {}, redo() {}, pick() {},
};
export const ActionsContext = createContext<Actions>(noop);
export const useActions = () => useContext(ActionsContext);
