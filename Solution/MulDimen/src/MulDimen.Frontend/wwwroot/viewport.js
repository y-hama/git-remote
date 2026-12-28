// 描画領域。届いた画像を表示し、マウスの操作を画像の画素で送る。
export function create(host) {
    const canvas = host.querySelector('canvas');
    const context = canvas.getContext('2d');
    let socket, closed = false, sizeTimer, wanted = null, last = null;
    let queued = {}, scheduled = false;
    // R を押しながらの左ドラッグは、右ドラッグと同じ。別の欄を操作した直後でも効くよう、画面全体で押下を見る。
    let turning = false;
    const life = new AbortController();
    const always = { signal: life.signal };

    const send = message => { if (socket?.readyState === WebSocket.OPEN) socket.send(JSON.stringify(message)); };

    function connect() {
        socket = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/viewport`);
        socket.binaryType = 'arraybuffer';
        socket.onopen = () => { if (wanted) send(wanted); };
        socket.onmessage = async e => { try { await show(e.data); } finally { send({ type: 'shown' }); } };
        socket.onclose = () => { if (!closed) setTimeout(connect, 500); };
    }

    async function show(buffer) {
        const header = new DataView(buffer);
        const image = await createImageBitmap(new Blob([new Uint8Array(buffer, 24)], { type: 'image/jpeg' }));
        if (canvas.width !== image.width || canvas.height !== image.height) {
            canvas.width = image.width;
            canvas.height = image.height;
        }
        context.drawImage(image, 0, 0);
        image.close();
        canvas.dataset.frame = header.getBigInt64(0, true);
        canvas.dataset.revision = header.getBigInt64(8, true);
        canvas.dataset.time = header.getFloat64(16, true);
        place();
    }

    // 画像の縦横比を保ち、画面の実寸に合わせて置く。
    function place() {
        if (!canvas.dataset.frame) return;
        const scale = Math.min(host.clientWidth / canvas.width, host.clientHeight / canvas.height);
        canvas.style.width = canvas.width * scale + 'px';
        canvas.style.height = canvas.height * scale + 'px';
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

    // 1回の画面更新につき、種類ごとに1通にまとめる。
    function queue(type, dx, dy) {
        const old = queued[type] ?? { dx: 0, dy: 0 };
        queued[type] = { dx: old.dx + dx, dy: old.dy + dy };
        if (scheduled) return;
        scheduled = true;
        requestAnimationFrame(() => {
            scheduled = false;
            for (const type in queued) send({ type, ...queued[type] });
            queued = {};
        });
    }

    host.addEventListener('pointerdown', e => {
        if (e.button !== 0 && e.button !== 2) return;
        e.preventDefault();
        host.focus();
        host.setPointerCapture(e.pointerId);
        const mode = e.shiftKey ? 'turn' : e.button === 2 || turning ? 'orbit' : 'pan';
        last = { mode, x: e.clientX, y: e.clientY };
    });
    host.addEventListener('pointermove', e => {
        if (!last) return;
        const scale = canvas.width / canvas.getBoundingClientRect().width;
        queue(last.mode, (e.clientX - last.x) * scale, (e.clientY - last.y) * scale);
        last = { ...last, x: e.clientX, y: e.clientY };
    });
    for (const end of ['pointerup', 'pointercancel', 'lostpointercapture'])
        host.addEventListener(end, () => last = null);
    host.addEventListener('wheel', e => {
        e.preventDefault();
        queue('zoom', -Math.sign(e.deltaY), 0);
    }, { passive: false });
    host.addEventListener('dblclick', () => send({ type: 'home' }));
    host.addEventListener('contextmenu', e => e.preventDefault());

    addEventListener('keydown', e => { if (e.code === 'KeyR' && !(e.ctrlKey || e.metaKey || e.altKey)) turning = true; }, always);
    addEventListener('keyup', e => { if (e.code === 'KeyR') turning = false; }, always);
    addEventListener('blur', () => turning = false, always);
    // 専用の画面で起動した時に、画面を閉じるとアプリも終わるようにする。
    addEventListener('pagehide', () => navigator.sendBeacon('/closing'), always);

    connect();
    return {
        dispose() {
            closed = true;
            life.abort();
            observer.disconnect();
            clearTimeout(sizeTimer);
            socket.close();
        }
    };
}
