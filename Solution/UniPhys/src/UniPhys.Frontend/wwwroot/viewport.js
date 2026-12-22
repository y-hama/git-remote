// 描画領域。届いたレイヤーを重ねて表示し、マウスの操作を画像の画素座標で送る。
const CLICK_DISTANCE = 4;

export function create(host) {
    const canvas = host.querySelector('canvas');
    const context = canvas.getContext('2d');
    const layers = [null, null, null];
    let socket, frame = null, closed = false, sizeTimer, wanted = null;
    let drag = null, queued = {}, scheduled = false;

    const send = message => { if (socket?.readyState === WebSocket.OPEN) socket.send(JSON.stringify(message)); };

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
        let offset = 4 + length;
        const next = await Promise.all(header.sizes.map((size, i) => {
            if (size < 0) return layers[i];
            const bytes = new Uint8Array(buffer, offset, size);
            offset += size;
            return size === 0 ? null : createImageBitmap(new Blob([bytes], { type: i === 0 ? 'image/jpeg' : 'image/png' }));
        }));
        next.forEach((image, i) => { if (layers[i] !== image) layers[i]?.close(); layers[i] = image; });
        if (canvas.width !== header.width || canvas.height !== header.height) {
            canvas.width = header.width;
            canvas.height = header.height;
        }
        context.clearRect(0, 0, canvas.width, canvas.height);
        for (const image of layers) if (image) context.drawImage(image, 0, 0);
        frame = header;
        canvas.dataset.frame = header.number;
        canvas.dataset.revision = header.revision;
        place();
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

    function onPress(mode) {
        if (!drag) {
            // 返事の前にボタンが離された。
            if (mode === 'gizmo') send({ type: 'release' });
            return;
        }
        drag.mode = mode;
        if (mode === 'gizmo') queue('gizmo', drag.last);
    }

    host.addEventListener('pointerdown', e => {
        if (e.target !== canvas && e.target !== host || !frame) return;
        if (e.button !== 0 && e.button !== 1) return;
        e.preventDefault();
        host.focus();
        host.setPointerCapture(e.pointerId);
        const at = pixel(e);
        const pan = e.button === 1 || e.shiftKey;
        drag = { start: at, last: at, sent: at, moved: false, mode: pan ? 'pan' : 'pending', frame: frame.number };
        if (!pan) send({ type: 'press', frame: frame.number, ...at });
    });

    host.addEventListener('pointermove', e => {
        if (!drag) return;
        const at = pixel(e);
        const threshold = CLICK_DISTANCE * devicePixelRatio;
        drag.last = at;
        if (!drag.moved && Math.hypot(at.x - drag.start.x, at.y - drag.start.y) <= threshold && drag.mode !== 'gizmo') return;
        drag.moved = true;
        if (drag.mode === 'gizmo') queue('gizmo', at);
        else if (drag.mode === 'camera' || drag.mode === 'pan') {
            queue(drag.mode === 'pan' ? 'pan' : 'orbit', { dx: at.x - drag.sent.x, dy: at.y - drag.sent.y });
            drag.sent = at;
        }
    });

    host.addEventListener('pointerup', () => {
        if (!drag) return;
        flush();
        if (drag.mode === 'gizmo') send({ type: 'release' });
        else if (!drag.moved && (drag.mode === 'camera' || drag.mode === 'pending')) send({ type: 'click', frame: drag.frame, ...drag.start });
        drag = null;
    });

    host.addEventListener('pointercancel', cancel);

    function cancel() {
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
        const mode = { w: 0, e: 1, r: 2 }[e.key.toLowerCase()];
        if (e.key === 'Escape') cancel();
        else if (mode !== undefined && !e.ctrlKey && !e.metaKey && !e.altKey) send({ type: 'mode', x: mode });
        else return;
        e.preventDefault();
    });

    connect();
    return {
        dispose() {
            closed = true;
            observer.disconnect();
            clearTimeout(sizeTimer);
            socket.close();
        }
    };
}
