// Scene ビュー (S12): 画像 (WebGL2) と、カメラ操作・描画解像度・ポインタ入力の転送。
// 画像は専用の WebSocket (/ws/frames) か WebView2 の共有メモリで受ける (Blazor の回線は通らない)。
// 物体の選択・ギズモ・輪郭は C# + SVG 側 (SceneView.razor) が描く。ここは入力をまとめて C# に渡すだけ。
(function () {
  const S = (window.env3dShell = window.env3dShell || {});

  // ---------- フレーム ----------
  const HEADER = 64, MAGIC = 0x33444e45;
  function readHeader(buf) {
    const v = new DataView(buf.buffer || buf, buf.byteOffset || 0, buf.byteLength);
    if (v.byteLength < HEADER || v.getUint32(0, true) !== MAGIC) throw new Error('bad frame header');
    return { sequence: Number(v.getBigInt64(8, true)), width: v.getInt32(16, true), height: v.getInt32(20, true), plane: v.getInt32(24, true), renderMs: v.getFloat32(28, true), publishUnixMs: v.getFloat64(32, true) };
  }

  const VS = `#version 300 es
in vec2 a_pos; out vec2 v_uv;
void main(){ v_uv = vec2(a_pos.x*0.5+0.5, 0.5-a_pos.y*0.5); gl_Position = vec4(a_pos,0.0,1.0); }`;
  const FS = `#version 300 es
precision mediump float; in vec2 v_uv; uniform sampler2D u_tex; out vec4 o_color;
void main(){ o_color = texture(u_tex, v_uv); }`;

  class ImageLayer {
    constructor(canvas) {
      this.canvas = canvas; this.pending = null; this.raf = 0; this.shown = 0; this.latencyMs = 0; this.center = null;
      this.texW = 0; this.texH = 0; this.onShown = null;
      const gl = canvas.getContext('webgl2', { antialias: false, alpha: false, preserveDrawingBuffer: false });
      if (!gl) throw new Error('WebGL2 を使えません');
      this.gl = gl;
      const prog = gl.createProgram();
      for (const [t, src] of [[gl.VERTEX_SHADER, VS], [gl.FRAGMENT_SHADER, FS]]) {
        const sh = gl.createShader(t); gl.shaderSource(sh, src); gl.compileShader(sh);
        if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(sh) || 'shader');
        gl.attachShader(prog, sh);
      }
      gl.linkProgram(prog);
      if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(prog) || 'link');
      gl.useProgram(prog);
      gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer());
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([-1, -1, 1, -1, -1, 1, 1, 1]), gl.STATIC_DRAW);
      const loc = gl.getAttribLocation(prog, 'a_pos');
      gl.enableVertexAttribArray(loc); gl.vertexAttribPointer(loc, 2, gl.FLOAT, false, 0, 0);
      this.tex = gl.createTexture(); gl.bindTexture(gl.TEXTURE_2D, this.tex);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
      gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
    }
    submit(frame) {
      if (this.pending) { this.pending.release && this.pending.release(); if (this.pending.ack && this.onDropped) this.onDropped(); }
      this.pending = frame;
      if (!this.raf) this.raf = requestAnimationFrame(() => this.draw());
    }
    draw() {
      this.raf = 0;
      const f = this.pending; this.pending = null;
      if (!f) return;
      const gl = this.gl, { width: w, height: h } = f.header;
      gl.bindTexture(gl.TEXTURE_2D, this.tex);
      if (w !== this.texW || h !== this.texH) { gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA8, w, h, 0, gl.RGBA, gl.UNSIGNED_BYTE, f.pixels); this.texW = w; this.texH = h; }
      else gl.texSubImage2D(gl.TEXTURE_2D, 0, 0, 0, w, h, gl.RGBA, gl.UNSIGNED_BYTE, f.pixels);
      const i = ((h >> 1) * w + (w >> 1)) * 4;
      this.center = [f.pixels[i], f.pixels[i + 1], f.pixels[i + 2]];
      f.release && f.release();
      const dpr = window.devicePixelRatio || 1;
      const cw = Math.max(1, Math.round(this.canvas.clientWidth * dpr)), ch = Math.max(1, Math.round(this.canvas.clientHeight * dpr));
      if (this.canvas.width !== cw || this.canvas.height !== ch) { this.canvas.width = cw; this.canvas.height = ch; }
      gl.viewport(0, 0, this.canvas.width, this.canvas.height);
      gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
      this.shown++;
      if (f.header.publishUnixMs > 0) {
        const l = Date.now() - f.header.publishUnixMs;
        this.latencyMs = this.latencyMs === 0 ? l : this.latencyMs * 0.9 + l * 0.1;
      }
      this.onShown && this.onShown(f);
    }
    dispose() { if (this.raf) cancelAnimationFrame(this.raf); this.pending && this.pending.release && this.pending.release(); this.pending = null; this.gl.deleteTexture(this.tex); }
  }

  // ---------- フレームの受信 (専用 WebSocket。WebView2 では共有メモリ) ----------
  function openFrames(onFrame) {
    const bridge = window.chrome && window.chrome.webview && window.chrome.webview.addEventListener ? window.chrome.webview : null;
    let ws = null, closed = false, retry = null;
    const planes = new Map();
    const onBuffer = (e) => {
      const raw = e.additionalData; const info = typeof raw === 'string' ? JSON.parse(raw) : raw;
      const old = planes.get(info.plane); if (old) bridge.releaseBuffer(old.buf);
      planes.set(info.plane, { buf: e.getBuffer(), info });
    };
    if (bridge) bridge.addEventListener('sharedbufferreceived', onBuffer);
    const sendJson = (type, payload) => { if (ws && ws.readyState === 1) ws.send(JSON.stringify({ v: 1, type, id: null, payload })); };
    function connect() {
      if (closed) return;
      ws = new WebSocket(`${location.protocol === 'https:' ? 'wss:' : 'ws:'}//${location.host}/ws/frames`);
      ws.binaryType = 'arraybuffer';
      ws.onopen = () => sendJson('session.hello', { clientVersion: 'blazor', preferredTransport: bridge ? 'shared' : 'webSocket' });
      ws.onmessage = (ev) => {
        if (typeof ev.data !== 'string') {
          try { const header = readHeader(ev.data); onFrame({ header, pixels: new Uint8Array(ev.data, HEADER, header.width * header.height * 4), ack: true }); } catch { }
          return;
        }
        let env; try { env = JSON.parse(ev.data); } catch { return; }
        if (env.type === 'frame.ready' && bridge) {
          const r = env.payload, p = planes.get(r.plane);
          const done = () => sendJson('frame.done', { plane: r.plane, generation: r.generation });
          if (!p || p.info.generation !== r.generation) return done();
          let header; try { header = readHeader(p.buf); } catch { return done(); }
          let released = false;
          onFrame({ header, pixels: new Uint8Array(p.buf, HEADER, header.width * header.height * 4), release: () => { if (!released) { released = true; done(); } } });
        }
      };
      ws.onclose = () => { if (!closed) retry = setTimeout(connect, 1000); };
    }
    connect();
    return {
      ack() { if (ws && ws.readyState === 1) ws.send('a'); },
      dispose() { closed = true; if (retry) clearTimeout(retry); if (ws) ws.close(); if (bridge) { bridge.removeEventListener('sharedbufferreceived', onBuffer); planes.forEach((p) => bridge.releaseBuffer(p.buf)); } },
    };
  }

  // ---------- カメラ (設計 02 §4。値はすべて倍精度) ----------
  const MAX_PITCH = Math.PI / 2 - 1e-3, MIN_D = 1e-12, MAX_D = 1e22;
  const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const scl = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
  const clamp = (x, lo, hi) => Math.min(hi, Math.max(lo, x));
  const forward = (c) => { const cp = Math.cos(c.pitch); return [-Math.sin(c.yaw) * cp, Math.sin(c.pitch), -Math.cos(c.yaw) * cp]; };
  const right = (c) => [Math.cos(c.yaw), 0, -Math.sin(c.yaw)];
  const up = (c) => { const f = forward(c), r = right(c); return [r[1] * f[2] - r[2] * f[1], r[2] * f[0] - r[0] * f[2], r[0] * f[1] - r[1] * f[0]]; };
  const pivot = (c) => add(c.position, scl(forward(c), c.distance));
  const rotation = (c) => { const cy = Math.cos(c.yaw / 2), sy = Math.sin(c.yaw / 2), cp = Math.cos(c.pitch / 2), sp = Math.sin(c.pitch / 2); return [cy * sp, sy * cp, -sy * sp, cy * cp]; };
  function fromPose(position, q, fov, distance) {
    const [x, y, z, w] = q;
    const fx = -(2 * (x * z + w * y)), fy = -(2 * (y * z - w * x)), fz = -(1 - 2 * (x * x + y * y));
    return { position: [...position], yaw: Math.atan2(-fx, -fz), pitch: clamp(Math.asin(clamp(fy, -1, 1)), -MAX_PITCH, MAX_PITCH), fovYDeg: fov, distance: clamp(distance, MIN_D, MAX_D) };
  }
  const look = (c, dx, dy, k = 0.004) => ({ ...c, yaw: c.yaw - dx * k, pitch: clamp(c.pitch - dy * k, -MAX_PITCH, MAX_PITCH) });
  function orbit(c, dx, dy, k = 0.006) { const p = pivot(c), t = look(c, dx, dy, k); return { ...t, position: add(p, scl(forward(t), -c.distance)) }; }
  function pan(c, dx, dy, h) { const wpp = (2 * c.distance * Math.tan((c.fovYDeg * Math.PI) / 360)) / Math.max(1, h); return { ...c, position: add(c.position, add(scl(right(c), -dx * wpp), scl(up(c), dy * wpp))) }; }
  function zoom(c, steps, f = 1.15) { const p = pivot(c), d = clamp(c.distance * Math.pow(f, -steps), MIN_D, MAX_D); return { ...c, distance: d, position: add(p, scl(forward(c), -d)) }; }
  function fly(c, m, dt, spd = 1.0) { const s = c.distance * spd * dt; return { ...c, position: add(c.position, add(add(scl(right(c), m[0] * s), scl([0, 1, 0], m[1] * s)), scl(forward(c), m[2] * s))) }; }

  // ---------- 描画解像度 (設計 02 §5) ----------
  const MAX_PIXELS = 1920 * 1080, MIN_LONG = 320;
  const round8 = (x) => Math.max(8, Math.round(x / 8) * 8);
  function renderResolution(cw, ch, dpr, scale) {
    let w = Math.max(1, cw * dpr) * scale, h = Math.max(1, ch * dpr) * scale;
    const px = w * h; if (px > MAX_PIXELS) { const k = Math.sqrt(MAX_PIXELS / px); w *= k; h *= k; }
    const lng = Math.max(w, h); if (lng < MIN_LONG) { const k = MIN_LONG / lng; w *= k; h *= k; }
    let W = round8(w), H = round8(h);
    while (W * H > MAX_PIXELS) { if (W >= H) W -= 8; else H -= 8; }
    return [W, H];
  }
  class AutoScale {
    constructor() { this.scale = 1; this.last = -Infinity; }
    update(now, renderMs, physicsMs, frameMs = 1000 / 60) {
      if (now - this.last < 500) return false;
      const budget = Math.max(2, frameMs - physicsMs); let next = this.scale;
      if (renderMs > budget * 0.9) next = Math.max(0.25, this.scale * Math.sqrt((budget * 0.7) / renderMs));
      else if (renderMs < budget * 0.5) next = Math.min(1, this.scale * 1.1);
      if (Math.abs(next - this.scale) < 1e-3) return false;
      this.scale = next; this.last = now; return true;
    }
    get reduced() { return this.scale < 1 - 1e-3; }
  }

  // ---------- Scene ビュー本体 ----------
  S.hasBridge = () => !!(window.chrome && window.chrome.webview && window.chrome.webview.addEventListener);
  S.sceneInit = function (root, canvas, dotnet, mode) {
    const st = { root, canvas, dotnet, mode: mode || '1', auto: new AutoScale(), cam: null, camMode: null, lastX: 0, lastY: 0, keys: new Set(),
      dirty: false, raf: 0, lastT: 0, physicsMs: 0, sentRes: '', resTimer: null, cssW: 0, cssH: 0, offs: [], disposed: false };
    root.__scene = st;
    let layer = null;
    try { layer = new ImageLayer(canvas); } catch (e) { dotnet.invokeMethodAsync('OnGlError', String(e)); }
    st.layer = layer;

    // 統計は 0.25 秒ごと (最後の 1 枚も必ず反映)
    let lastUpdate = 0, shownAtLast = 0, latest = null, timer = null;
    const flush = () => {
      timer = null; const f = latest; if (!f || !layer) return; latest = null;
      const now = performance.now();
      const fps = lastUpdate ? ((layer.shown - shownAtLast) * 1000) / (now - lastUpdate) : 0;
      lastUpdate = now; shownAtLast = layer.shown;
      dotnet.invokeMethodAsync('OnFrameStats', f.header.sequence, f.header.width, f.header.height, f.header.renderMs, fps, layer.latencyMs, layer.center);
    };
    if (layer) layer.onDropped = () => st.frames.ack();
    if (layer) layer.onShown = (f) => {
      latest = f;
      if (f.ack) st.frames.ack();
      if (!timer) timer = setTimeout(flush, Math.max(0, lastUpdate + 250 - performance.now()));
    };
    st.frames = openFrames((f) => {
      if (!layer) return;
      layer.submit(f);
      if (st.mode === 'auto' && st.auto.update(performance.now(), f.header.renderMs, st.physicsMs)) {
        dotnet.invokeMethodAsync('OnAutoReduced', st.auto.reduced ? st.auto.scale : null);
        scheduleRes();
      }
    });

    // 大きさ → 描画解像度
    const applyRes = () => {
      st.resTimer = null;
      if (st.cssW <= 0 || st.cssH <= 0) return;
      const scale = st.mode === 'auto' ? st.auto.scale : Number(st.mode);
      const [w, h] = renderResolution(st.cssW, st.cssH, window.devicePixelRatio || 1, scale);
      const key = `${w}x${h}`; if (key === st.sentRes) return; st.sentRes = key;
      dotnet.invokeMethodAsync('OnResolution', w, h);
    };
    const scheduleRes = () => { if (st.resTimer) clearTimeout(st.resTimer); st.resTimer = setTimeout(applyRes, 100); };
    st.scheduleRes = scheduleRes;
    const ro = new ResizeObserver((es) => {
      const r = es[0].contentRect; st.cssW = r.width; st.cssH = r.height;
      dotnet.invokeMethodAsync('OnSize', r.width, r.height); scheduleRes();
    });
    ro.observe(root); st.offs.push(() => ro.disconnect());

    // カメラ操作 (Unity 準拠)
    const on = (t, h, o) => { root.addEventListener(t, h, o); st.offs.push(() => root.removeEventListener(t, h, o)); };
    const onWin = (t, h) => { window.addEventListener(t, h); st.offs.push(() => window.removeEventListener(t, h)); };
    const markDirty = () => {
      st.dirty = true;
      if (!st.raf) st.raf = requestAnimationFrame(() => {
        st.raf = 0; if (!st.dirty || !st.cam) return; st.dirty = false;
        const c = st.cam, q = rotation(c);
        dotnet.invokeMethodAsync('OnCamera', c.position[0], c.position[1], c.position[2], q[0], q[1], q[2], q[3], c.fovYDeg, c.distance);
      });
    };
    const flyLoop = () => {
      st.lastT = performance.now();
      const loop = () => {
        if (st.camMode !== 'look' || !st.cam) return;
        const now = performance.now(), dt = Math.min(0.1, (now - st.lastT) / 1000); st.lastT = now;
        const k = st.keys;
        const m = [(k.has('d') ? 1 : 0) - (k.has('a') ? 1 : 0), (k.has('e') ? 1 : 0) - (k.has('q') ? 1 : 0), (k.has('w') ? 1 : 0) - (k.has('s') ? 1 : 0)];
        if (m[0] || m[1] || m[2]) { st.cam = fly(st.cam, m, dt); markDirty(); }
        requestAnimationFrame(loop);
      };
      requestAnimationFrame(loop);
    };
    on('contextmenu', (e) => e.preventDefault());
    on('pointerdown', (e) => {
      if (!st.cam || e.target.closest('.gizmo-tools')) return;
      if (e.button === 2) st.camMode = 'look'; else if (e.button === 1) st.camMode = 'pan'; else if (e.button === 0 && e.altKey) st.camMode = 'orbit'; else return;
      e.preventDefault(); st.lastX = e.clientX; st.lastY = e.clientY;
      root.setPointerCapture && root.setPointerCapture(e.pointerId);
      if (st.camMode === 'look') flyLoop();
    });
    onWin('pointermove', (e) => {
      if (!st.camMode || !st.cam) return;
      const dx = e.clientX - st.lastX, dy = e.clientY - st.lastY; st.lastX = e.clientX; st.lastY = e.clientY;
      st.cam = st.camMode === 'look' ? look(st.cam, dx, dy) : st.camMode === 'orbit' ? orbit(st.cam, dx, dy) : pan(st.cam, dx, dy, root.clientHeight);
      markDirty();
    });
    onWin('pointerup', () => { st.camMode = null; st.keys.clear(); });
    on('wheel', (e) => { if (!st.cam) return; e.preventDefault(); st.cam = zoom(st.cam, -e.deltaY / (e.deltaMode === 1 ? 3 : 100)); markDirty(); }, { passive: false });
    const key = (e, pressed) => {
      if (st.camMode !== 'look') return;
      const k = e.key.toLowerCase(); if (k.length !== 1 || !'wasdqe'.includes(k)) return;
      if (pressed) st.keys.add(k); else st.keys.delete(k); e.preventDefault();
    };
    onWin('keydown', (e) => key(e, true)); onWin('keyup', (e) => key(e, false));

    // 左ボタンの操作 (選択・ギズモ・引っ張り) は C# へ。移動は描画ごとに 1 回にまとめる
    let tracking = false, pendingMove = null, moveRaf = 0;
    const uv = (e) => { const r = root.getBoundingClientRect(); return [(e.clientX - r.left) / r.width, (e.clientY - r.top) / r.height]; };
    const send = (type, e) => { const [u, v] = uv(e); dotnet.invokeMethodAsync('OnPointer', type, u, v, e.button, e.buttons, e.ctrlKey || e.metaKey, e.shiftKey, e.altKey); };
    const flushMove = () => { moveRaf = 0; if (pendingMove) { const e = pendingMove; pendingMove = null; send('move', e); } };
    on('pointerdown', (e) => {
      if (e.button !== 0 || e.altKey || e.target.closest('.gizmo-tools')) return;
      tracking = true; root.setPointerCapture && root.setPointerCapture(e.pointerId); e.preventDefault(); send('down', e);
    });
    const move = (e) => { if (e.buttons === 0 && !tracking) { if (!root.contains(e.target)) return; } pendingMove = e; if (!moveRaf) moveRaf = requestAnimationFrame(flushMove); };
    onWin('pointermove', move);
    onWin('pointerup', (e) => { if (!tracking) return; tracking = false; if (pendingMove) { flushMove(); } send('up', e); });
    scheduleRes();
  };

  S.sceneSetCamera = (root, pos, rot, fov, dist) => { const st = root.__scene; if (st && !st.camMode) st.cam = fromPose(pos, rot, fov, dist); else if (st && !st.cam) st.cam = fromPose(pos, rot, fov, dist); };
  S.sceneSetMode = (root, mode) => { const st = root.__scene; if (!st) return; st.mode = mode; st.auto = new AutoScale(); st.dotnet.invokeMethodAsync('OnAutoReduced', null); st.scheduleRes(); };
  S.sceneSetPhysicsMs = (root, ms) => { const st = root.__scene; if (st) st.physicsMs = ms; };
  S.sceneResend = (root) => { const st = root.__scene; if (st) { st.sentRes = ''; st.scheduleRes(); } };
  S.sceneDispose = (root) => {
    const st = root.__scene; if (!st) return; st.disposed = true;
    if (st.raf) cancelAnimationFrame(st.raf); if (st.resTimer) clearTimeout(st.resTimer);
    st.offs.forEach((o) => o()); st.frames && st.frames.dispose(); st.layer && st.layer.dispose(); root.__scene = null;
  };
})();
