// 区画の境界をドラッグで動かす。幅はこのブラウザに保存する。
const limits = { '--left': [180, 520, 1], '--right': [260, 640, -1], '--stats': [60, 500, -1], '--unit': [320, 1200, -1] };

export function start() {
    const root = document.documentElement;
    for (const name in limits) {
        const saved = localStorage.getItem('uniphys' + name);
        if (saved) root.style.setProperty(name, saved);
    }
    document.addEventListener('pointerdown', down => {
        const name = down.target.dataset?.split;
        if (!name) return;
        down.preventDefault();
        const [min, max, sign] = limits[name];
        const horizontal = down.target.classList.contains('split-h');
        const at = e => horizontal ? e.clientY : e.clientX;
        const origin = at(down);
        const size = parseFloat(getComputedStyle(root).getPropertyValue(name));
        const move = e => {
            const value = Math.min(max, Math.max(min, size + sign * (at(e) - origin))) + 'px';
            root.style.setProperty(name, value);
            localStorage.setItem('uniphys' + name, value);
        };
        const up = () => {
            document.removeEventListener('pointermove', move);
            document.removeEventListener('pointerup', up);
        };
        document.addEventListener('pointermove', move);
        document.addEventListener('pointerup', up);
    });
    addEventListener('beforeunload', e => {
        if (document.querySelector('[data-unsaved]')) e.preventDefault();
    });
    addEventListener('pagehide', () => navigator.sendBeacon('/closing'));
    tips();
    numbers();
}

// 数値の欄の共通の操作。左の札を左右に引くか、欄で上下キーを押すと、値が増減する。
// Shift は10倍、Ctrl は10分の1。確定は、手で入力した時と同じ change で知らせる。
function numbers() {
    // 値の大きさに合った刻み。0.01 〜 値の100分の1の桁。
    const stepFor = v => Math.pow(10, Math.max(-2, Math.floor(Math.log10(Math.abs(v) || 1)) - 1));
    const scale = e => e.shiftKey ? 10 : e.ctrlKey || e.metaKey ? 0.1 : 1;
    const write = (input, value) => input.value = String(Number(value.toPrecision(10)));
    const commit = input => input.dispatchEvent(new Event('change', { bubbles: true }));
    document.addEventListener('keydown', e => {
        const input = e.target;
        if (!(input instanceof HTMLInputElement) || !input.hasAttribute('data-number') || (e.key !== 'ArrowUp' && e.key !== 'ArrowDown')) return;
        const value = Number(input.value);
        if (input.value.trim() === '' || !Number.isFinite(value)) return;
        e.preventDefault();
        write(input, value + (e.key === 'ArrowUp' ? 1 : -1) * stepFor(value) * scale(e));
        commit(input);
    });
    document.addEventListener('pointerdown', down => {
        if (down.button !== 0 || !down.target.hasAttribute?.('data-scrub')) return;
        const input = down.target.nextElementSibling;
        const origin = Number(input.value);
        if (!Number.isFinite(origin)) return;
        down.preventDefault();
        const step = stepFor(origin);
        let moved = false;
        const move = e => {
            moved = true;
            write(input, origin + Math.round((e.clientX - down.clientX) / 4) * step * scale(e));
        };
        const up = () => {
            removeEventListener('pointermove', move);
            removeEventListener('pointerup', up);
            if (moved && Number(input.value) !== origin) commit(input);
        };
        addEventListener('pointermove', move);
        addEventListener('pointerup', up);
    });
}

// 説明の i の印に重ねた時と、キーで選んだ時に、説明を出す。区画の外にはみ出せるように、画面に直接置く。
function tips() {
    const box = document.createElement('div');
    box.className = 'tip-box';
    box.setAttribute('role', 'tooltip');
    const hide = () => box.remove();
    const show = e => {
        const mark = e.target instanceof Element ? e.target.closest('.tip') : null;
        if (!mark) return hide();
        box.textContent = mark.dataset.tip;
        document.body.append(box);
        const at = mark.getBoundingClientRect(), size = box.getBoundingClientRect();
        box.style.left = Math.max(4, Math.min(at.left, innerWidth - size.width - 4)) + 'px';
        box.style.top = (at.bottom + 6 + size.height > innerHeight ? at.top - size.height - 6 : at.bottom + 6) + 'px';
    };
    document.addEventListener('pointerover', show);
    document.addEventListener('focusin', show);
    document.addEventListener('focusout', hide);
    document.addEventListener('scroll', hide, true);
    document.addEventListener('keydown', e => { if (e.key === 'Escape') hide(); });
    // 印を押しても、入っている欄の切り替えは起こさない。
    document.addEventListener('click', e => {
        if (e.target instanceof Element && e.target.closest('.tip') && !e.target.closest('button')) e.preventDefault();
    });
}

// 画面全体のキー操作。文字を入れている所では、ブラウザとエディタの操作をそのまま使う（保存と開くだけは、ブラウザに任せない）。
let listening;
export function shortcuts(app) {
    listening?.abort();
    listening = new AbortController();
    addEventListener('keydown', e => {
        const target = e.target instanceof Element ? e.target : document.body;
        const typing = target.closest('textarea, .monaco-editor, input:not([type=checkbox]):not([type=radio]):not([type=range]), [contenteditable=true]');
        const ctrl = e.ctrlKey || e.metaKey;
        const key = e.key.toLowerCase();
        let command;
        if (e.altKey || e.isComposing) return;
        if (ctrl && key === 's') command = e.shiftKey ? 'save-as' : 'save';
        else if (ctrl && key === 'o') command = 'open';
        else if (e.key === 'Escape') {
            // 開いているメニューは、外を押した時と同じように閉じる。
            const backdrop = document.querySelector('.backdrop');
            if (backdrop) { backdrop.click(); return; }
            if (typing && !document.querySelector('.modal')) return;
            command = 'escape';
        }
        else if (typing) return;
        else if (e.key === 'F1') command = 'help';
        // 再生の操作。メニューや画面の上の別の画面、時刻のつまみ、印の欄では、そこの操作に任せる。
        // 運転の操作が出ていて描画領域に合わせている時の Space は、ブレーキに使う。
        else if (!ctrl && (e.code === 'Space' || e.key === '.' || e.key === 'Home')) {
            if (target.closest('.popup, .modal, .timeline, input') || (e.code === 'Space' && target.closest('.viewport') && document.querySelector('[data-testid=pad]'))) return;
            command = e.code === 'Space' ? 'play-pause' : e.key === '.' ? 'step' : 'reset';
        }
        else if (ctrl && key === 'z') command = e.shiftKey ? 'redo' : 'undo';
        else if (ctrl && key === 'y') command = 'redo';
        else if (ctrl && key === 'd') command = 'duplicate';
        else if (ctrl && key === 'g') command = 'group';
        else if (!ctrl && e.key === 'Delete') command = 'delete';
        else if (!ctrl && e.key === 'End') {
            if (target.closest('.popup, .modal, .timeline, select, input')) return;
            command = 'drop';
        }
        else if (!ctrl && e.key === 'F2') command = 'rename';
        else if (!ctrl && key === 'f') {
            if (target.closest('.popup, .modal, select')) return;
            command = 'focus';
        }
        else return;
        e.preventDefault();
        // 画面の上に別の画面が出ている間は、下のシーンを変えない。
        if (command !== 'escape' && document.querySelector('.modal')) return;
        if (!e.repeat || command === 'undo' || command === 'redo' || command === 'step') app.invokeMethodAsync('Shortcut', command);
    }, { signal: listening.signal });
}
