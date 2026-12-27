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
}
