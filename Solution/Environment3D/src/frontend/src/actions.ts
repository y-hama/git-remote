import { createContext, useContext } from 'react';
import type { Connection } from './net/connection';
import type { CameraMessage } from './net/protocol.gen';

/** パネルからの操作。パネルは WebSocket を直接呼ばずにこれを使う (テストで差し替える)。 */
export interface Actions {
  play(): void;
  pause(): void;
  step(count?: number): void;
  reset(): void;
  setTimeScale(scale: number): void;
  setCamera(c: CameraMessage): void;
  setResolution(width: number, height: number): void;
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
  };
}

const noop: Actions = { play() {}, pause() {}, step() {}, reset() {}, setTimeScale() {}, setCamera() {}, setResolution() {} };
export const ActionsContext = createContext<Actions>(noop);
export const useActions = () => useContext(ActionsContext);
