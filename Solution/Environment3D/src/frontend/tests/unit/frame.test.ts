import { expect, test } from 'vitest';
import { FRAME_HEADER_SIZE, parseFrame, readFrameHeader } from '../../src/net/frame';

function makeFrame(seq: number, w: number, h: number): ArrayBuffer {
  const buf = new ArrayBuffer(FRAME_HEADER_SIZE + w * h * 4);
  const v = new DataView(buf);
  v.setUint32(0, 0x33444e45, true);
  v.setInt32(4, 1, true);
  v.setBigInt64(8, BigInt(seq), true);
  v.setInt32(16, w, true);
  v.setInt32(20, h, true);
  v.setInt32(24, 2, true);
  v.setFloat32(28, 1.5, true);
  v.setFloat64(32, 1.7e12 + 0.25, true);
  new Uint8Array(buf, FRAME_HEADER_SIZE).fill(7);
  return buf;
}

test('フレームヘッダを C# と同じ形式で読む', () => {
  const f = parseFrame(makeFrame(42, 4, 3));
  expect(f.header).toEqual({ sequence: 42, width: 4, height: 3, plane: 2, renderMs: 1.5, publishUnixMs: 1.7e12 + 0.25 });
  expect(f.pixels.length).toBe(48);
  expect(f.pixels[0]).toBe(7);
});

test('壊れたデータは例外', () => {
  expect(() => readFrameHeader(new ArrayBuffer(64))).toThrow();
  expect(() => parseFrame(makeFrame(1, 4, 3).slice(0, 70))).toThrow();
});
