import { useMemo, useRef, useState } from 'react';
import { useActions } from '../actions';
import { t } from '../i18n';
import { useSceneStore, type EntityDoc } from '../store/sceneStore';
import { createLight, createPreset, createShape, LIGHT_KINDS, PRESET_KINDS, SHAPE_KINDS } from './sceneOps';

interface Node {
  e: EntityDoc;
  children: Node[];
}

/** Hierarchy: 木構造、選択、名前の変更 (F2・ダブルクリック)、検索、表示の切替、ドラッグで親子付け、右クリックで作成 (設計 03 §6)。 */
export function Hierarchy() {
  const actions = useActions();
  const scene = useSceneStore((s) => s.scene);
  const selection = useSceneStore((s) => s.selection);
  const [query, setQuery] = useState('');
  const [collapsed, setCollapsed] = useState<Set<number>>(new Set());
  const [renaming, setRenaming] = useState<number | null>(null);
  const [menu, setMenu] = useState<{ x: number; y: number; parent: number | null } | null>(null);
  const dragId = useRef<number | null>(null);

  const roots = useMemo(() => buildTree(scene?.entities ?? []), [scene]);
  const visibleIds = useMemo(() => matchSet(scene?.entities ?? [], query), [scene, query]);

  const click = (e: React.MouseEvent, id: number) => {
    const st = useSceneStore.getState();
    if (e.ctrlKey || e.metaKey) st.applyPick(id, true);
    else st.select([id]);
  };

  const row = (n: Node, depth: number): React.ReactNode => {
    if (visibleIds && !visibleIds.has(n.e.id)) return null;
    const id = n.e.id;
    const open = !collapsed.has(id) || !!visibleIds;
    return (
      <li key={id}>
        <div
          className={`tree-row${selection.includes(id) ? ' selected' : ''}${n.e.visible ? '' : ' hidden-entity'}`}
          style={{ paddingLeft: 4 + depth * 14 }}
          data-testid={`entity-${id}`}
          draggable
          onDragStart={(ev) => {
            dragId.current = id;
            ev.dataTransfer.effectAllowed = 'move';
          }}
          onDragOver={(ev) => ev.preventDefault()}
          onDrop={(ev) => {
            ev.preventDefault();
            ev.stopPropagation();
            const src = dragId.current;
            dragId.current = null;
            if (src !== null && src !== id) actions.edit([{ op: 'reparent', entity: src, parent: id }], t('hierarchy.reparent'));
          }}
          onClick={(ev) => click(ev, id)}
          onDoubleClick={() => setRenaming(id)}
          onContextMenu={(ev) => {
            ev.preventDefault();
            setMenu({ x: ev.clientX, y: ev.clientY, parent: id });
          }}
        >
          <button
            className="twisty"
            aria-label={open ? t('hierarchy.collapse') : t('hierarchy.expand')}
            style={{ visibility: n.children.length ? 'visible' : 'hidden' }}
            onClick={(ev) => {
              ev.stopPropagation();
              const c = new Set(collapsed);
              if (c.has(id)) c.delete(id);
              else c.add(id);
              setCollapsed(c);
            }}
          >
            {open ? '▾' : '▸'}
          </button>
          {renaming === id ? (
            <RenameInput
              initial={n.e.name}
              onDone={(name) => {
                setRenaming(null);
                if (name !== null && name !== n.e.name) actions.edit([{ op: 'rename', entity: id, name }]);
              }}
            />
          ) : (
            <span className="tree-name">{n.e.name || t('hierarchy.unnamed', { id })}</span>
          )}
          <button
            className="eye"
            title={n.e.visible ? t('hierarchy.hide') : t('hierarchy.show')}
            aria-label={n.e.visible ? t('hierarchy.hide') : t('hierarchy.show')}
            onClick={(ev) => {
              ev.stopPropagation();
              actions.edit([{ op: 'setVisible', entity: id, visible: !n.e.visible }]);
            }}
          >
            {n.e.visible ? '👁' : '—'}
          </button>
        </div>
        {open && n.children.length > 0 && <ul>{n.children.map((c) => row(c, depth + 1))}</ul>}
      </li>
    );
  };

  return (
    <div
      className="panel-body hierarchy"
      data-testid="panel-hierarchy"
      tabIndex={0}
      onKeyDown={(e) => {
        if (e.key === 'F2' && selection.length) {
          e.preventDefault();
          setRenaming(selection[selection.length - 1]);
        }
      }}
      onDragOver={(e) => e.preventDefault()}
      onDrop={() => {
        // 何もない所に落とすと最上位へ
        const src = dragId.current;
        dragId.current = null;
        if (src !== null) actions.edit([{ op: 'reparent', entity: src, parent: null }], t('hierarchy.reparent'));
      }}
      onContextMenu={(e) => {
        e.preventDefault();
        setMenu({ x: e.clientX, y: e.clientY, parent: null });
      }}
      onClick={(e) => {
        setMenu(null);
        if (e.target === e.currentTarget) useSceneStore.getState().select([]);
      }}
    >
      <div className="hierarchy-head">
        <input type="search" placeholder={t('hierarchy.search')} aria-label={t('hierarchy.search')} value={query} onChange={(e) => setQuery(e.target.value)} />
        <button
          onClick={(e) => {
            e.stopPropagation();
            const r = e.currentTarget.getBoundingClientRect();
            setMenu({ x: r.left, y: r.bottom, parent: null });
          }}
        >
          {t('hierarchy.create')}
        </button>
      </div>
      {!scene || scene.entities.length === 0 ? (
        <p className="muted">{t('hierarchy.empty')}</p>
      ) : (
        <ul className="tree">{roots.map((n) => row(n, 0))}</ul>
      )}
      {menu && (
        <div className="context-menu" role="menu" style={{ left: menu.x, top: menu.y }} onClick={(e) => e.stopPropagation()}>
          {SHAPE_KINDS.map((k) => (
            <button
              key={k}
              role="menuitem"
              onClick={() => {
                createShape(actions, k, t(`shape.${k}`), menu.parent);
                setMenu(null);
              }}
            >
              {t('hierarchy.createShape', { shape: t(`shape.${k}`) })}
            </button>
          ))}
          <hr />
          {LIGHT_KINDS.map((k) => (
            <button
              key={`light-${k}`}
              role="menuitem"
              onClick={() => {
                createLight(actions, k, t(`enum.light.${k}`), menu.parent);
                setMenu(null);
              }}
            >
              {t('hierarchy.createShape', { shape: t(`enum.light.${k}`) })}
            </button>
          ))}
          <hr />
          {PRESET_KINDS.map((k) => (
            <button
              key={`preset-${k}`}
              role="menuitem"
              title={t(`preset.${k}.hint`)}
              onClick={() => {
                createPreset(actions, k, t(`preset.${k}`), menu.parent);
                setMenu(null);
              }}
            >
              {t('hierarchy.createShape', { shape: t(`preset.${k}`) })}
            </button>
          ))}
        </div>
      )}
    </div>
  );
}

function RenameInput({ initial, onDone }: { initial: string; onDone: (name: string | null) => void }) {
  const [v, setV] = useState(initial);
  const done = useRef(false);
  const finish = (name: string | null) => {
    if (done.current) return;
    done.current = true;
    onDone(name);
  };
  return (
    <input
      className="rename"
      autoFocus
      aria-label={t('hierarchy.rename')}
      value={v}
      onClick={(e) => e.stopPropagation()}
      onChange={(e) => setV(e.target.value)}
      onBlur={() => finish(v)}
      onKeyDown={(e) => {
        e.stopPropagation();
        if (e.key === 'Enter') finish(v);
        if (e.key === 'Escape') finish(null);
      }}
    />
  );
}

export function buildTree(entities: EntityDoc[]): Node[] {
  const nodes = new Map(entities.map((e) => [e.id, { e, children: [] as Node[] }]));
  const roots: Node[] = [];
  for (const e of entities) {
    const n = nodes.get(e.id)!;
    const p = e.parent != null ? nodes.get(e.parent) : undefined;
    if (p) p.children.push(n);
    else roots.push(n);
  }
  return roots;
}

/** 検索語に合うものとその祖先。検索語がなければ null (全部表示)。 */
export function matchSet(entities: EntityDoc[], query: string): Set<number> | null {
  const q = query.trim().toLowerCase();
  if (!q) return null;
  const byId = new Map(entities.map((e) => [e.id, e]));
  const out = new Set<number>();
  for (const e of entities) {
    if (!e.name.toLowerCase().includes(q)) continue;
    let cur: EntityDoc | undefined = e;
    while (cur && !out.has(cur.id)) {
      out.add(cur.id);
      cur = cur.parent != null ? byId.get(cur.parent) : undefined;
    }
  }
  return out;
}
