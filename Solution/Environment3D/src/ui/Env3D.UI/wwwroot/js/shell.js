// 画面の骨組み (S12): ツールバー + dockview。パネルは Blazor のカスタム要素 (e3d-*) を載せる。
// dockview は defaultRenderer: 'always' が必須 (既定だと非表示のタブの Razor コンポーネントが数秒後に破棄され、状態が失われる)。
(function () {
  const S = (window.env3dShell = window.env3dShell || {});
  const KEY = 'env3d.layout.v1';
  const PANELS = ['scene', 'hierarchy', 'inspector', 'console', 'graphs', 'approximations'];
  let api = null, titles = {};

  function applyDefault() {
    api.clear();
    const t = (id) => titles[id] || id;
    api.addPanel({ id: 'scene', component: 'scene', title: t('scene') });
    api.addPanel({ id: 'hierarchy', component: 'hierarchy', title: t('hierarchy'), position: { referencePanel: 'scene', direction: 'left' }, initialWidth: 220 });
    api.addPanel({ id: 'inspector', component: 'inspector', title: t('inspector'), position: { referencePanel: 'scene', direction: 'right' }, initialWidth: 300 });
    api.addPanel({ id: 'console', component: 'console', title: t('console'), position: { referencePanel: 'scene', direction: 'below' }, initialHeight: 200 });
    api.addPanel({ id: 'graphs', component: 'graphs', title: t('graphs'), position: { referencePanel: 'console', direction: 'within' } });
    api.addPanel({ id: 'approximations', component: 'approximations', title: t('approximations'), position: { referencePanel: 'console', direction: 'within' } });
    const c = api.getPanel('console'); if (c) c.api.setActive();
  }
  function restore() {
    const json = localStorage.getItem(KEY);
    if (json) {
      try { api.fromJSON(JSON.parse(json)); if (api.getPanel('scene')) return; } catch { /* 既定に戻す */ }
    }
    applyDefault();
  }
  const save = () => { try { localStorage.setItem(KEY, JSON.stringify(api.toJSON())); } catch { } };

  S.resetLayout = () => { localStorage.removeItem(KEY); applyDefault(); save(); };

  S.start = function (config) {
    titles = config.titles || {};
    const { createDockview } = window['dockview-core'];
    const root = document.getElementById('dock');
    api = createDockview(root, {
      className: 'dockview-theme-dark',
      defaultRenderer: 'always',
      createComponent: (o) => {
        const el = document.createElement('div');
        el.className = 'dock-panel-host';
        el.style.cssText = 'height:100%;width:100%;overflow:hidden';
        return { element: el, init: () => { const x = document.createElement('e3d-' + o.name); x.style.cssText = 'display:block;height:100%'; el.appendChild(x); }, dispose() { } };
      },
    });
    restore();
    api.onDidLayoutChange(save);
    S.api = api;
  };

  // メニュー: 項目を押したら閉じる
  document.addEventListener('click', (e) => {
    const btn = e.target.closest && e.target.closest('.menu-items button');
    if (btn) { const d = btn.closest('details'); if (d) d.open = false; }
  });

  // Inspector の入力欄は Enter で確定 (フォーカスを外す)
  document.addEventListener('keydown', (e) => {
    if (e.key === 'Enter' && e.target.matches && e.target.matches('.insp-row input:not([type=checkbox]):not([type=color])')) e.target.blur();
  });

  // ---- ショートカットと題名 (C# の ShellHost が受ける) ----
  let host = null, dirty = false;
  const isText = (t) => !!t && (t.tagName === 'INPUT' || t.tagName === 'TEXTAREA' || t.isContentEditable);
  window.addEventListener('keydown', (e) => {
    if (!host || isText(e.target)) return;
    const k = e.key.toLowerCase(), mod = e.ctrlKey || e.metaKey;
    let handled;
    if (!mod) handled = e.key === 'Delete';
    else handled = (k === 's' || k === 'o' || k === 'z' || k === 'y' || k === 'd' || k === 'c' || k === 'v');
    if (!handled) return;
    e.preventDefault();
    host.invokeMethodAsync('OnKey', e.key, mod, e.shiftKey);
  });
  window.addEventListener('beforeunload', (e) => { if (dirty) e.preventDefault(); });
  S.registerHost = (ref) => { host = ref; };
  S.setTitle = (title, isDirty) => { document.title = title; dirty = isDirty; };

  // ---- グラフ (uPlot) ----
  const COLORS = ['#7fb3ff', '#8be08b', '#e0a0ff', '#ffb070', '#70e0e0', '#ff8fb0'];
  const plots = new WeakMap();
  S.graphs = function (box, keys, labels, data, text) {
    let st = plots.get(box);
    if (st && st.keys === keys) { st.plot.setData(data); return; }
    if (st) { st.plot.destroy(); st.ro.disconnect(); }
    const size = () => ({ width: Math.max(200, box.clientWidth), height: Math.max(120, box.clientHeight - 30) });
    const opts = {
      ...size(),
      scales: { x: { time: false }, y: { distr: 3 } },
      axes: [
        { stroke: '#aaa', grid: { stroke: '#333' }, label: text.step },
        { stroke: '#aaa', grid: { stroke: '#333' }, label: text.relError, values: (_u, v) => v.map((x) => x.toExponential(0)) },
      ],
      series: [{}, ...labels.map((l, i) => ({ label: l, stroke: COLORS[i % COLORS.length], spanGaps: true, width: 1.5 })),
        { label: text.notice, stroke: '#7fb3ff', dash: [4, 4], width: 1, points: { show: false } },
        { label: text.warning, stroke: '#f0c040', dash: [4, 4], width: 1, points: { show: false } }],
      legend: { live: false },
    };
    const plot = new uPlot(opts, data, box);
    const ro = new ResizeObserver(() => plot.setSize(size()));
    ro.observe(box);
    plots.set(box, { plot, keys, ro });
  };
  S.graphsDispose = (box) => { const st = plots.get(box); if (st) { st.plot.destroy(); st.ro.disconnect(); plots.delete(box); } };
})();
