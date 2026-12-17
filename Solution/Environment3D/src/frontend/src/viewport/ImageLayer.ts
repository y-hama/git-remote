import type { Frame } from '../net/frame';

const VS = `#version 300 es
in vec2 a_pos;
out vec2 v_uv;
void main() {
  v_uv = vec2(a_pos.x * 0.5 + 0.5, 0.5 - a_pos.y * 0.5);
  gl_Position = vec4(a_pos, 0.0, 1.0);
}`;

const FS = `#version 300 es
precision mediump float;
in vec2 v_uv;
uniform sampler2D u_tex;
out vec4 o_color;
void main() { o_color = texture(u_tex, v_uv); }`;

/**
 * バックエンドの画像を WebGL2 のテクスチャに転送し、全面の四角形に貼る (設計 02 §3.3)。
 * 拡大縮小は双一次補間。古いフレームは捨て、描画の機会 (requestAnimationFrame) ごとに最新の 1 枚だけを転送する。
 */
export class ImageLayer {
  private gl: WebGL2RenderingContext;
  private tex: WebGLTexture;
  private texW = 0;
  private texH = 0;
  private pending: Frame | null = null;
  private raf = 0;
  /** 表示したフレーム数 (テスト・統計用)。 */
  shown = 0;
  /** 受け取ったが表示前に新しいものに置き換えられたフレーム数。 */
  dropped = 0;
  onShown: ((f: Frame) => void) | null = null;
  /** 直前に表示した画像の中央の画素 (RGB)。 */
  centerSample: [number, number, number] = [0, 0, 0];
  /** 送り出しから表示までの遅延 (ミリ秒、指数移動平均)。 */
  latencyMs = 0;

  constructor(private readonly canvas: HTMLCanvasElement) {
    const gl = canvas.getContext('webgl2', { antialias: false, alpha: false, preserveDrawingBuffer: false });
    if (!gl) throw new Error('WebGL2 を使えません');
    this.gl = gl;
    const prog = gl.createProgram()!;
    for (const [type, src] of [
      [gl.VERTEX_SHADER, VS],
      [gl.FRAGMENT_SHADER, FS],
    ] as const) {
      const sh = gl.createShader(type)!;
      gl.shaderSource(sh, src);
      gl.compileShader(sh);
      if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(sh) ?? 'シェーダのエラー');
      gl.attachShader(prog, sh);
    }
    gl.linkProgram(prog);
    if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(prog) ?? 'リンクのエラー');
    gl.useProgram(prog);
    const vbo = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, vbo);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([-1, -1, 1, -1, -1, 1, 1, 1]), gl.STATIC_DRAW);
    const loc = gl.getAttribLocation(prog, 'a_pos');
    gl.enableVertexAttribArray(loc);
    gl.vertexAttribPointer(loc, 2, gl.FLOAT, false, 0, 0);
    this.tex = gl.createTexture()!;
    gl.bindTexture(gl.TEXTURE_2D, this.tex);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
    gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
  }

  /** フレームを受け取る。次の描画の機会に表示する (それまでに次が来たら古い方は捨てる)。 */
  submit(frame: Frame): void {
    if (this.pending) {
      this.dropped++;
      this.pending.release?.();
    }
    this.pending = frame;
    if (!this.raf) this.raf = requestAnimationFrame(() => this.draw());
  }

  private draw(): void {
    this.raf = 0;
    const f = this.pending;
    this.pending = null;
    if (!f) return;
    const gl = this.gl;
    const { width: w, height: h } = f.header;
    gl.bindTexture(gl.TEXTURE_2D, this.tex);
    if (w !== this.texW || h !== this.texH) {
      gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA8, w, h, 0, gl.RGBA, gl.UNSIGNED_BYTE, f.pixels);
      this.texW = w;
      this.texH = h;
    } else {
      gl.texSubImage2D(gl.TEXTURE_2D, 0, 0, 0, w, h, gl.RGBA, gl.UNSIGNED_BYTE, f.pixels);
    }
    // テクスチャへの転送が終われば元の画素は不要 (共有メモリの面を返す)。統計用に中央の画素だけ写しておく
    const i = ((h >> 1) * w + (w >> 1)) * 4;
    this.centerSample = [f.pixels[i], f.pixels[i + 1], f.pixels[i + 2]];
    f.release?.();
    this.resizeCanvas();
    gl.viewport(0, 0, this.canvas.width, this.canvas.height);
    gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
    this.shown++;
    if (f.header.publishUnixMs > 0) {
      const latency = Date.now() - f.header.publishUnixMs;
      this.latencyMs = this.latencyMs === 0 ? latency : this.latencyMs * 0.9 + latency * 0.1;
    }
    this.onShown?.(f);
  }

  /** キャンバスの画素数を表示の大きさ (CSS ピクセル × DPI) に合わせる。 */
  private resizeCanvas(): void {
    const dpr = window.devicePixelRatio || 1;
    const w = Math.max(1, Math.round(this.canvas.clientWidth * dpr));
    const h = Math.max(1, Math.round(this.canvas.clientHeight * dpr));
    if (this.canvas.width !== w || this.canvas.height !== h) {
      this.canvas.width = w;
      this.canvas.height = h;
    }
  }

  dispose(): void {
    if (this.raf) cancelAnimationFrame(this.raf);
    this.pending?.release?.();
    this.pending = null;
    this.gl.deleteTexture(this.tex);
  }
}
