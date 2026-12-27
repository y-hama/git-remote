// 区画の境界をドラッグで動かす。幅はこのブラウザに保存する。
const limits = { '--left': [180, 520, 1], '--right': [180, 520, -1], '--tree': [100, 700, 1], '--stats': [60, 500, -1], '--unit': [320, 1200, -1] };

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
        else if (ctrl && key === 'z') command = e.shiftKey ? 'redo' : 'undo';
        else if (ctrl && key === 'y') command = 'redo';
        else if (ctrl && key === 'd') command = 'duplicate';
        else if (ctrl && key === 'g') command = 'group';
        else if (!ctrl && e.key === 'Delete') command = 'delete';
        else if (!ctrl && e.key === 'F2') command = 'rename';
        else return;
        e.preventDefault();
        // 画面の上に別の画面が出ている間は、下のシーンを変えない。
        if (command !== 'escape' && document.querySelector('.modal')) return;
        if (!e.repeat || command === 'undo' || command === 'redo') app.invokeMethodAsync('Shortcut', command);
    }, { signal: listening.signal });
}
