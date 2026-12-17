import { expect, test } from 'vitest';
import { Connection } from '../../src/net/connection';
import { FRAME_HEADER_SIZE, type Frame } from '../../src/net/frame';
import { sharedFrameSource, type SharedBufferEvent, type WebViewBridge } from '../../src/net/frameSource';

class FakeSocket {
  readyState = 1;
  binaryType = 'blob';
  sent: { type: string; payload: unknown }[] = [];
  onopen: (() => void) | null = null;
  onmessage: ((e: { data: unknown }) => void) | null = null;
  onclose: (() => void) | null = null;
  send(s: string) {
    const e = JSON.parse(s);
    this.sent.push({ type: e.type, payload: e.payload });
  }
  close() {}
  receive(type: string, payload: unknown) {
    this.onmessage?.({ data: JSON.stringify({ v: 1, type, id: null, payload }) });
  }
}

class FakeBridge implements WebViewBridge {
  handler: ((e: SharedBufferEvent) => void) | null = null;
  released: ArrayBuffer[] = [];
  addEventListener(_t: 'sharedbufferreceived', h: (e: SharedBufferEvent) => void) {
    this.handler = h;
  }
  removeEventListener() {
    this.handler = null;
  }
  releaseBuffer(b: ArrayBuffer) {
    this.released.push(b);
  }
  post(buf: ArrayBuffer, plane: number, generation: number) {
    this.handler?.({ getBuffer: () => buf, additionalData: { plane, generation, width: 2, height: 1 } });
  }
}

function plane(seq: number, planeNo: number): ArrayBuffer {
  const buf = new ArrayBuffer(FRAME_HEADER_SIZE + 8);
  const v = new DataView(buf);
  v.setUint32(0, 0x33444e45, true);
  v.setInt32(4, 1, true);
  v.setBigInt64(8, BigInt(seq), true);
  v.setInt32(16, 2, true);
  v.setInt32(20, 1, true);
  v.setInt32(24, planeNo, true);
  return buf;
}

test('共有メモリ: frame.ready で面を読み、使い終えたら frame.done を返す。古い世代は即返す', () => {
  (globalThis as unknown as { WebSocket: { OPEN: number } }).WebSocket = { OPEN: 1 };
  let sock: FakeSocket | null = null;
  const conn = new Connection('ws://x/ws', () => (sock = new FakeSocket()) as unknown as WebSocket, 1e9, 'shared');
  conn.connect();
  const bridge = new FakeBridge();
  const got: Frame[] = [];
  const off = sharedFrameSource(conn, bridge).subscribe((f) => got.push(f));

  const p0 = plane(7, 0);
  bridge.post(p0, 0, 1);
  sock!.receive('frame.ready', { plane: 0, sequence: 7, generation: 1 });
  expect(got).toHaveLength(1);
  expect(got[0].header.sequence).toBe(7);
  expect(sock!.sent.filter((s) => s.type === 'frame.done')).toHaveLength(0);
  got[0].release!();
  got[0].release!(); // 2 回呼んでも 1 回だけ返す
  expect(sock!.sent.filter((s) => s.type === 'frame.done')).toEqual([{ type: 'frame.done', payload: { plane: 0, generation: 1 } }]);

  sock!.receive('frame.ready', { plane: 0, sequence: 8, generation: 2 }); // まだ新しい面が届いていない
  expect(got).toHaveLength(1);
  expect(sock!.sent.filter((s) => s.type === 'frame.done')).toHaveLength(2);

  bridge.post(plane(9, 0), 0, 2); // 作り直された面 → 古い面は解放
  expect(bridge.released).toEqual([p0]);
  off();
  expect(bridge.released).toHaveLength(2);
  conn.dispose();
});
