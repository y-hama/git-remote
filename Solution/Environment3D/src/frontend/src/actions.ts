import { createContext, useContext } from 'react';
import type { Connection } from './net/connection';

/** パネルからの操作。パネルは WebSocket を直接呼ばずにこれを使う (テストで差し替える)。 */
export interface Actions {
  play(): void;
  pause(): void;
  step(count?: number): void;
  reset(): void;
  setTimeScale(scale: number): void;
}

export function connectionActions(conn: Connection): Actions {
  return {
    play: () => conn.send('sim.play', {}),
    pause: () => conn.send('sim.pause', {}),
    step: (count = 1) => conn.send('sim.step', { count }),
    reset: () => conn.send('sim.reset', {}),
    setTimeScale: (scale) => conn.send('sim.setTimeScale', { scale }),
  };
}

const noop: Actions = { play() {}, pause() {}, step() {}, reset() {}, setTimeScale() {} };
export const ActionsContext = createContext<Actions>(noop);
export const useActions = () => useContext(ActionsContext);
