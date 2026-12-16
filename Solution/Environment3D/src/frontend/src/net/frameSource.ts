import { createContext, useContext } from 'react';
import { parseFrame, type Frame } from './frame';
import type { Connection } from './connection';

/** フレームの受信元。WebSocket 転送路と共有メモリ転送路 (S02-T02) は同じ形でフレームを渡す。 */
export interface FrameSource {
  subscribe(listener: (f: Frame) => void): () => void;
}

/** WebSocket のバイナリメッセージから受け取る。 */
export function webSocketFrameSource(conn: Connection): FrameSource {
  return {
    subscribe(listener) {
      return conn.onBinary((data) => {
        try {
          listener(parseFrame(data));
        } catch {
          /* 壊れたフレームは捨てる */
        }
      });
    },
  };
}

const none: FrameSource = { subscribe: () => () => {} };
export const FrameSourceContext = createContext<FrameSource>(none);
export const useFrameSource = () => useContext(FrameSourceContext);
