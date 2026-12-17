// 画像の表示 (本番の ImageLayer 相当): WebSocket のバイナリ → WebGL2 のテクスチャ。最新の 1 枚だけを描く
window.imageLayerStats = { received: 0, shown: 0, dropped: 0, lastSeq: 0, latencyMs: 0, gl: false };
window.startImageLayer = function (canvasId, w, h) {
  w = Number(new URLSearchParams(location.search).get('w') ?? w); h = Number(new URLSearchParams(location.search).get('h') ?? h);
  const canvas = document.getElementById(canvasId);
  const gl = canvas.getContext('webgl2', { antialias: false, alpha: false });
  const st = window.imageLayerStats;
  st.gl = !!gl;
  if (!gl) return;
  const sh = (t, s) => { const o = gl.createShader(t); gl.shaderSource(o, s); gl.compileShader(o); return o; };
  const p = gl.createProgram();
  gl.attachShader(p, sh(gl.VERTEX_SHADER, '#version 300 es\nin vec2 a;out vec2 v;void main(){v=vec2(a.x*.5+.5,.5-a.y*.5);gl_Position=vec4(a,0,1);}'));
  gl.attachShader(p, sh(gl.FRAGMENT_SHADER, '#version 300 es\nprecision mediump float;in vec2 v;uniform sampler2D t;out vec4 o;void main(){o=texture(t,v);}'));
  gl.linkProgram(p); gl.useProgram(p);
  gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer());
  gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([-1, -1, 1, -1, -1, 1, 1, 1]), gl.STATIC_DRAW);
  const loc = gl.getAttribLocation(p, 'a'); gl.enableVertexAttribArray(loc); gl.vertexAttribPointer(loc, 2, gl.FLOAT, false, 0, 0);
  const tex = gl.createTexture(); gl.bindTexture(gl.TEXTURE_2D, tex);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
  gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA8, w, h, 0, gl.RGBA, gl.UNSIGNED_BYTE, null);
  let pending = null;
  const ws = new WebSocket(`ws://${location.host}/ws/frames?w=${w}&h=${h}`);
  ws.binaryType = 'arraybuffer';
  ws.onmessage = (e) => {
    st.received++;
    if (pending) st.dropped++;
    pending = e.data;
  };
  const draw = () => {
    if (pending) {
      const dv = new DataView(pending);
      st.lastSeq = Number(dv.getBigInt64(8, true));
      st.latencyMs = Date.now() - dv.getFloat64(32, true);
      gl.texSubImage2D(gl.TEXTURE_2D, 0, 0, 0, w, h, gl.RGBA, gl.UNSIGNED_BYTE, new Uint8Array(pending, 64));
      gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
      pending = null; st.shown++;
      if (ws.readyState === 1) ws.send('a');
    }
    requestAnimationFrame(draw);
  };
  requestAnimationFrame(draw);
};
