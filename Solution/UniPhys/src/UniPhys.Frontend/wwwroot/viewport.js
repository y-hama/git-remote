// 描画領域。届いた画像を表示し、マウスの操作を画像の画素座標で送る。
const CLICK_DISTANCE = 4;
// 押している間の移動。配列によらないよう、キーの位置で判定する。
const WALK_KEYS = { KeyW: [0, -1], KeyS: [0, 1], KeyA: [-1, 0], KeyD: [1, 0] };
// 選んでいる物の操作。押している間だけ働く。[前後, 左右, ブレーキか停止, 上下]。出ているボタンのキーだけが効く。
const PAD_KEYS = { ArrowUp: [1, 0, 0, 0], ArrowDown: [-1, 0, 0, 0], ArrowLeft: [0, 1, 0, 0], ArrowRight: [0, -1, 0, 0], Space: [0, 0, 1, 0], KeyE: [0, 0, 0, 1], KeyQ: [0, 0, 0, -1] };
const MODE_KEYS = { Digit1: 0, Digit2: 1, Digit3: 2 };
// 1秒に動く量。画面の短辺に対する割合。
const WALK_SPEED = 0.8;

export function create(host) {
    const canvas = host.querySelector('canvas');
    const context = canvas.getContext('2d');
    const monitors = host.querySelector('.monitors');
    let socket, frame = null, closed = false, sizeTimer, wanted = null;
    let drag = null, queued = {}, scheduled = false;
    // 左ボタンの返事が届く前に終わったドラッグの移動量。
    let missed = null;
    // 続けてクリックした回数。ドラッグや他のボタンを挟むと 0 に戻る。
    let clicks = 0;
    const held = new Set();
    let walked = 0;
    // 押している操作。キーは押した名前、ボタンはポインターの番号で覚える。
    const pads = new Map();
    let operated = '0,0,0,0';
    // R を押しながらの左ドラッグは、右ドラッグと同じ。別の欄を操作した直後でも効くよう、画面全体で押下を見る。
    let turning = false;
    const keys = new AbortController();
    addEventListener('keydown', e => { if (e.code === 'KeyR' && !(e.ctrlKey || e.metaKey || e.altKey)) turning = true; }, { signal: keys.signal });
    addEventListener('keyup', e => { if (e.code === 'KeyR') turning = false; }, { signal: keys.signal });
    addEventListener('blur', () => turning = false, { signal: keys.signal });

    const send = message => { if (socket?.readyState === WebSocket.OPEN) socket.send(JSON.stringify(message)); };

    function operate() {
        const sum = [0, 0, 0, 0];
        for (const code of new Set(pads.values()))
            PAD_KEYS[code].forEach((v, i) => sum[i] += v);
        if (operated === String(sum)) return;
        operated = String(sum);
        send({ type: 'operate', drive: sum[0], steer: sum[1], brake: sum[2], lift: sum[3] });
    }

    function connect() {
        socket = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/viewport`);
        socket.binaryType = 'arraybuffer';
        socket.onopen = () => { if (wanted) send(wanted); };
        socket.onmessage = async e => {
            if (typeof e.data === 'string') return onPress(JSON.parse(e.data).press);
            try { await show(e.data); } finally { send({ type: 'shown' }); }
        };
        socket.onclose = () => { if (!closed) setTimeout(connect, 500); };
    }

    async function show(buffer) {
        const length = new DataView(buffer).getInt32(0, true);
        const header = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer, 4, length)));
        let at = 4 + length;
        const decode = size => createImageBitmap(new Blob([new Uint8Array(buffer, (at += size) - size, size)], { type: 'image/jpeg' }));
        const [image, ...pictures] = await Promise.all([header, ...header.cameras].map(p => decode(p.length)));
        if (canvas.width !== header.width || canvas.height !== header.height) {
            canvas.width = header.width;
            canvas.height = header.height;
        }
        context.drawImage(image, 0, 0);
        image.close();
        header.cameras.forEach((camera, i) => {
            const screen = monitor(camera, i);
            screen.getContext('2d').drawImage(pictures[i], 0, 0);
            pictures[i].close();
            screen.dataset.frame = header.number;
        });
        while (monitors.children.length > header.cameras.length) monitors.lastChild.remove();
        // 起動してすぐキーで動かせるようにする。
        if (!frame && document.activeElement === document.body) host.focus();
        frame = header;
        canvas.dataset.frame = header.number;
        canvas.dataset.revision = header.revision;
        host.querySelector('.estimated-note')?.toggleAttribute('hidden', !header.estimated);
        place();
    }

    // i 番目の、カメラの映像を出す所。押すと、そのカメラから見た画面に切り替える。
    function monitor({ id, name, width, height }, i) {
        let tile = monitors.children[i];
        if (!tile) {
            tile = monitors.appendChild(document.createElement('button'));
            tile.append(document.createElement('canvas'), document.createElement('span'));
            tile.dataset.testid = 'monitor';
            tile.tabIndex = -1;
            tile.onclick = () => send({ type: 'camera', id: tile.dataset.camera });
        }
        const [screen, label] = tile.children;
        if (screen.width !== width || screen.height !== height) [screen.width, screen.height] = [width, height];
        if (label.textContent !== name) label.textContent = name;
        tile.dataset.camera = id;
        return screen;
    }

    // 画像の縦横比を保ち、画面の実寸に合わせて置く。
    function place() {
        if (!frame) return;
        const scale = Math.min(host.clientWidth / frame.width, host.clientHeight / frame.height);
        canvas.style.width = frame.width * scale + 'px';
        canvas.style.height = frame.height * scale + 'px';
    }

    const observer = new ResizeObserver(() => {
        place();
        clearTimeout(sizeTimer);
        sizeTimer = setTimeout(() => {
            const width = Math.round(host.clientWidth * devicePixelRatio), height = Math.round(host.clientHeight * devicePixelRatio);
            if (width < 16 || height < 16) return;
            wanted = { type: 'size', width, height };
            send(wanted);
        }, 150);
    });
    observer.observe(host);

    function pixel(e) {
        const box = canvas.getBoundingClientRect();
        return { x: (e.clientX - box.left) * canvas.width / box.width, y: (e.clientY - box.top) * canvas.height / box.height };
    }

    // 1回の画面更新につき1通にまとめる。視点は移動量を足し、ハンドルは最新の位置だけを残す。
    function queue(type, message) {
        const old = queued[type];
        queued[type] = old && 'dx' in message ? { ...message, dx: old.dx + message.dx, dy: old.dy + message.dy } : message;
        if (scheduled) return;
        scheduled = true;
        requestAnimationFrame(flush);
    }

    function flush() {
        scheduled = false;
        for (const type in queued) send({ type, ...queued[type] });
        queued = {};
    }

    // 前に送った位置からの移動を送る。
    function slide(mode) {
        queue(mode, { dx: drag.last.x - drag.sent.x, dy: drag.last.y - drag.sent.y });
        drag.sent = drag.last;
    }

    function onPress(mode) {
        if (!drag) {
            // 返事の前にボタンが離された。
            if (mode === 'gizmo') send({ type: 'release' });
            else if (mode === 'pan' && missed) queue('pan', missed);
            missed = null;
            return;
        }
        drag.mode = mode;
        if (mode === 'gizmo') queue('gizmo', drag.last);
        else if (mode === 'pan' && drag.moved) slide(mode);
    }

    host.addEventListener('pointerdown', e => {
        const pad = e.target.closest?.('[data-pad]');
        if (!pad) return;
        // 押したまま外へ出ても、離すまで続ける。キーの操作も続けられるよう、描画領域に合わせておく。
        e.preventDefault();
        host.focus();
        pad.setPointerCapture(e.pointerId);
        pads.set(e.pointerId, pad.dataset.pad);
        operate();
    });
    for (const end of ['pointerup', 'pointercancel', 'lostpointercapture'])
        host.addEventListener(end, e => { if (pads.delete(e.pointerId)) operate(); });

    host.addEventListener('pointerdown', e => {
        if (e.target !== canvas && e.target !== host || !frame) return;
        if (e.button > 2) return;
        e.preventDefault();
        host.focus();
        host.setPointerCapture(e.pointerId);
        const at = pixel(e);
        // 左はハンドルをつかめたかの返事を待ち、つかめなければ平行移動にする。
        // Ctrl か Shift を押しながらの左ドラッグは、範囲で囲んで選ぶ。
        const toggle = e.ctrlKey || e.metaKey || e.shiftKey;
        const mode = e.button === 0 && turning ? 'orbit' : e.button === 0 && toggle ? 'box' : ['pending', 'walk', 'orbit'][e.button];
        missed = null;
        drag = { start: at, last: at, sent: at, moved: false, mode, frame: frame.number, button: e.button, toggle };
        if (mode === 'pending') send({ type: 'press', frame: frame.number, ...at });
    });

    host.addEventListener('pointermove', e => {
        if (!drag) return;
        const at = pixel(e);
        const threshold = CLICK_DISTANCE * devicePixelRatio;
        drag.last = at;
        if (!drag.moved && Math.hypot(at.x - drag.start.x, at.y - drag.start.y) <= threshold && drag.mode !== 'gizmo') return;
        drag.moved = true;
        if (drag.mode === 'box') frameBox(drag.start, at);
        else if (drag.mode === 'gizmo') queue('gizmo', at);
        else if (drag.mode === 'pan' || drag.mode === 'walk' || drag.mode === 'orbit') slide(drag.mode);
    });

    host.addEventListener('pointerup', e => {
        if (!drag) return;
        flush();
        const clicked = !drag.moved && (drag.mode === 'pan' || drag.mode === 'pending' || drag.mode === 'box');
        clicks = clicked ? clicks + 1 : 0;
        if (drag.mode === 'gizmo') send({ type: 'release' });
        else if (clicked) send({ type: 'click', frame: drag.frame, ...drag.start, toggle: drag.toggle });
        else if (drag.mode === 'box') send({ type: 'box', frame: drag.frame, ...drag.start, x2: drag.last.x, y2: drag.last.y });
        // 右ボタンを動かさずに離したら、押した物のメニューを出す。
        else if (!drag.moved && drag.button === 2) send({ type: 'click', menu: true, frame: drag.frame, ...drag.start, clientX: e.clientX, clientY: e.clientY });
        else if (drag.mode === 'pending') missed = { dx: drag.last.x - drag.sent.x, dy: drag.last.y - drag.sent.y };
        rubber.hidden = true;
        drag = null;
    });

    // 初めの視点に戻す。2回の間隔は OS の設定に従う。
    host.addEventListener('dblclick', () => {
        if (clicks >= 2) send({ type: 'home' });
        clicks = 0;
    });

    host.addEventListener('pointercancel', cancel);

    // 範囲で選ぶ時の枠。画素の座標を、画面の位置に直して置く。
    const rubber = host.appendChild(document.createElement('div'));
    rubber.className = 'rubber';
    rubber.dataset.testid = 'rubber';
    rubber.hidden = true;
    function frameBox(a, b) {
        const box = canvas.getBoundingClientRect(), own = host.getBoundingClientRect();
        const sx = box.width / canvas.width, sy = box.height / canvas.height;
        Object.assign(rubber.style, {
            left: box.left - own.left + Math.min(a.x, b.x) * sx + 'px', top: box.top - own.top + Math.min(a.y, b.y) * sy + 'px',
            width: Math.abs(a.x - b.x) * sx + 'px', height: Math.abs(a.y - b.y) * sy + 'px',
        });
        rubber.hidden = false;
    }

    function cancel() {
        rubber.hidden = true;
        if (drag?.mode === 'gizmo') {
            queued = {};
            send({ type: 'cancel' });
        }
        drag = null;
    }

    host.addEventListener('wheel', e => {
        e.preventDefault();
        queue('zoom', { dx: -Math.sign(e.deltaY), dy: 0 });
    }, { passive: false });

    host.addEventListener('keydown', e => {
        if (e.target.closest?.('.timeline')) return;   // 時刻のつまみは、矢印のキーで動かせる。
        else if (e.key === 'Escape') cancel();
        else if (e.ctrlKey || e.metaKey || e.altKey) return;
        else if (e.code in MODE_KEYS) send({ type: 'mode', x: MODE_KEYS[e.code] });
        else if (e.code in WALK_KEYS) {
            if (held.size === 0) {
                walked = performance.now();
                requestAnimationFrame(walk);
            }
            held.add(e.code);
        }
        else return;
        e.preventDefault();
    });

    host.addEventListener('keyup', e => held.delete(e.code));

    // 操作のボタンが出ている間は、画面のどこに合わせていても、そのキーは物の操作に使う。
    // 一覧やボタンやつまみのキー操作より優先する。文字を入れている所と、上に出した画面とメニューでは使わない。
    function operating(e) {
        if (!(e.code in PAD_KEYS) || e.ctrlKey || e.metaKey || e.altKey || e.isComposing || !host.querySelector(`[data-pad=${e.code}]`)) return false;
        const target = e.target instanceof Element ? e.target : document.body;
        if (target.closest('textarea, .monaco-editor, input:not([type=checkbox]):not([type=radio]):not([type=range]):not([type=button]), [contenteditable=true]')) return false;
        // 止まっている時の時刻のつまみは、矢印のキーで動かす。
        if (e.code.startsWith('Arrow') && target.closest('.timeline[data-running=false]')) return false;
        return !document.querySelector('.modal, .backdrop, .popup');
    }
    addEventListener('keydown', e => {
        if (!operating(e)) return;
        e.preventDefault();
        e.stopPropagation();
        pads.set(e.code, e.code);
        operate();
    }, { capture: true, signal: keys.signal });
    addEventListener('keyup', e => {
        if (!pads.delete(e.code)) return;
        e.preventDefault();
        e.stopPropagation();
        operate();
    }, { capture: true, signal: keys.signal });
    addEventListener('blur', () => {
        pads.clear();
        operate();
    }, { signal: keys.signal });
    // 押したまま別の場所へ移ると、離したことが届かない。
    host.addEventListener('blur', () => {
        held.clear();
    });
    host.addEventListener('contextmenu', e => e.preventDefault());

    function walk(now) {
        if (held.size === 0 || closed) return;
        const step = WALK_SPEED * Math.min(canvas.width, canvas.height) * Math.min(Math.max(now - walked, 0), 100) / 1000;
        walked = now;
        let dx = 0, dy = 0;
        for (const code of held) {
            dx += WALK_KEYS[code][0] * step;
            dy += WALK_KEYS[code][1] * step;
        }
        if (dx || dy) queue('walk', { dx, dy });
        requestAnimationFrame(walk);
    }

    connect();
    return {
        dispose() {
            closed = true;
            keys.abort();
            observer.disconnect();
            clearTimeout(sizeTimer);
            socket.close();
        }
    };
}
