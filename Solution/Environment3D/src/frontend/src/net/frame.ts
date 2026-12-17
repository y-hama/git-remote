/** フレームのヘッダ (64 バイト、リトルエンディアン)。C# の Env3D.Protocol.FrameHeader と同じ形式。 */
export interface FrameHeader {
  sequence: number;
  width: number;
  height: number;
  plane: number;
  renderMs: number;
  /** 送り出した時刻 (Unix 時刻のミリ秒)。表示までの遅延の計測に使う。 */
  publishUnixMs: number;
}

export const FRAME_HEADER_SIZE = 64;
const MAGIC = 0x33444e45;
const VERSION = 1;

export function readFrameHeader(buf: ArrayBuffer | ArrayBufferView): FrameHeader {
  const view =
    buf instanceof ArrayBuffer ? new DataView(buf) : new DataView(buf.buffer, buf.byteOffset, buf.byteLength);
  if (view.byteLength < FRAME_HEADER_SIZE || view.getUint32(0, true) !== MAGIC) throw new Error('フレームヘッダではありません');
  const ver = view.getInt32(4, true);
  if (ver !== VERSION) throw new Error(`未対応のヘッダ版 ${ver}`);
  return {
    sequence: Number(view.getBigInt64(8, true)),
    width: view.getInt32(16, true),
    height: view.getInt32(20, true),
    plane: view.getInt32(24, true),
    renderMs: view.getFloat32(28, true),
    publishUnixMs: view.getFloat64(32, true),
  };
}

/** 受信したフレーム (画素は RGBA8、上の行から)。 */
export interface Frame {
  header: FrameHeader;
  pixels: Uint8Array;
  /** 読み終えたら呼ぶ (共有メモリの面を返す)。WebSocket 転送路では不要。 */
  release?: () => void;
}

/** WebSocket のバイナリメッセージからフレームを取り出す。 */
export function parseFrame(data: ArrayBuffer): Frame {
  const header = readFrameHeader(data);
  const n = header.width * header.height * 4;
  if (data.byteLength < FRAME_HEADER_SIZE + n) throw new Error('フレームの画素が足りません');
  return { header, pixels: new Uint8Array(data, FRAME_HEADER_SIZE, n) };
}
