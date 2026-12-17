import { createContext, useContext } from 'react';
import { parseFrame, type Frame } from './frame';
import type { Connection } from './connection';
import type { FrameReady } from './protocol.gen';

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

/** WebView2 の chrome.webview のうち、共有メモリの受け取りに使う部分。 */
export interface WebViewBridge {
  addEventListener(type: 'sharedbufferreceived', h: (e: SharedBufferEvent) => void): void;
  removeEventListener(type: 'sharedbufferreceived', h: (e: SharedBufferEvent) => void): void;
  releaseBuffer(buffer: ArrayBuffer): void;
}

export interface SharedBufferEvent {
  getBuffer(): ArrayBuffer;
  additionalData: unknown;
}

interface PlaneInfo {
  plane: number;
  generation: number;
  width: number;
  height: number;
}

/** WebView2 の中で動いているときの chrome.webview (なければ null)。 */
export function getWebViewBridge(): WebViewBridge | null {
  const w = window as unknown as { chrome?: { webview?: WebViewBridge } };
  return w.chrome?.webview ?? null;
}

/**
 * 共有メモリ転送路 (設計 02 §3.3)。面 (3 枚) は sharedbufferreceived で受け取り、frame.ready で面番号の通知を受けて表示する。
 * 表示に使い終えたら frame.done で面を返す。世代 (generation) が合わない通知は古いので、すぐ返して捨てる。
 */
export function sharedFrameSource(conn: Connection, bridge: WebViewBridge): FrameSource {
  return {
    subscribe(listener) {
      const planes = new Map<number, { buf: ArrayBuffer; info: PlaneInfo }>();
      const onBuffer = (e: SharedBufferEvent) => {
        const raw = e.additionalData;
        const info = (typeof raw === 'string' ? JSON.parse(raw) : raw) as PlaneInfo;
        const old = planes.get(info.plane);
        if (old) bridge.releaseBuffer(old.buf);
        planes.set(info.plane, { buf: e.getBuffer(), info });
      };
      bridge.addEventListener('sharedbufferreceived', onBuffer);
      const done = (r: { plane: number; generation: number }) => conn.send('frame.done', { plane: r.plane, generation: r.generation });
      const off = conn.on('frame.ready', (r: FrameReady) => {
        const p = planes.get(r.plane);
        if (!p || p.info.generation !== r.generation) {
          done(r);
          return;
        }
        let frame: Frame;
        try {
          frame = parseFrame(p.buf);
        } catch {
          done(r);
          return;
        }
        let released = false;
        frame.release = () => {
          if (released) return;
          released = true;
          done(r);
        };
        listener(frame);
      });
      return () => {
        off();
        bridge.removeEventListener('sharedbufferreceived', onBuffer);
        planes.forEach((p) => bridge.releaseBuffer(p.buf));
        planes.clear();
      };
    },
  };
}

/** 複数の受信元をまとめる (サーバは接続ごとにどちらか一方だけで送る)。 */
export function combinedFrameSource(...sources: FrameSource[]): FrameSource {
  return {
    subscribe(listener) {
      const offs = sources.map((s) => s.subscribe(listener));
      return () => offs.forEach((o) => o());
    },
  };
}

const none: FrameSource = { subscribe: () => () => {} };
export const FrameSourceContext = createContext<FrameSource>(none);
export const useFrameSource = () => useContext(FrameSourceContext);
