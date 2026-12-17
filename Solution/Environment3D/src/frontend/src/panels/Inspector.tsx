import { massInfo, type ShapeDoc } from './mass';
import { useEffect, useState } from 'react';
import { useActions } from '../actions';
import { t, tOr } from '../i18n';
import type { ComponentSchemaInfo, FieldInfo } from '../net/protocol.gen';
import { useSceneStore, type EntityDoc } from '../store/sceneStore';
import type { Quat, Vec3 } from '../viewport/camera';
import { eulerToQuat, quatToEuler } from '../viewport/euler';
import { RENDER_SCHEMA } from './sceneOps';

/**
 * Inspector: 名前、Transform、コンポーネントごとの欄 (設計 03 §6)。欄はスキーマ (scene.schemas) から作る。
 * 値は確定 (Enter・フォーカスが外れる) したときに 1 回だけ編集を送る。
 */
export function Inspector() {
  const scene = useSceneStore((s) => s.scene);
  const selection = useSceneStore((s) => s.selection);
  const schemas = useSceneStore((s) => s.schemas);
  const id = selection[selection.length - 1];
  const e = scene?.entities.find((x) => x.id === id);
  if (!e) {
    const renderSchema = schemas.find((s) => s.name === RENDER_SCHEMA);
    return (
      <div className="panel-body inspector" data-testid="panel-inspector">
        <p className="muted">{t('inspector.none')}</p>
        {scene && renderSchema && <RenderSection schema={renderSchema} value={(scene.render ?? {}) as Record<string, unknown>} />}
      </div>
    );
  }
  return (
    <div className="panel-body inspector" data-testid="panel-inspector">
      {selection.length > 1 && <p className="muted">{t('inspector.multi', { count: selection.length })}</p>}
      <NameRow e={e} />
      <TransformSection e={e} />
      {Object.entries(e.components).map(([name, value]) => {
        const schema = schemas.find((s) => s.name === name);
        return schema ? (
          <ComponentSection key={name} e={e} schema={schema} value={(value ?? {}) as Record<string, unknown>} />
        ) : (
          <UnknownSection key={name} e={e} name={name} value={value} />
        );
      })}
      <AddComponent e={e} schemas={schemas} />
    </div>
  );
}

/** シーン全体の描画設定 (空・露出・格子など)。変更は 1 回の元に戻すで戻る。 */
function RenderSection({ schema, value }: { schema: ComponentSchemaInfo; value: Record<string, unknown> }) {
  const actions = useActions();
  return (
    <section className="insp-section" data-testid="render-settings">
      <h4>{schema.displayName}</h4>
      {schema.fields.map((f) => (
        <FieldRow
          key={f.key}
          field={f}
          scope={schema.name}
          value={value[f.key]}
          onCommit={(v) => actions.edit([{ op: 'setRender', value: { ...value, [f.key]: v } }], `${schema.displayName}: ${f.displayName}`)}
        />
      ))}
    </section>
  );
}

function NameRow({ e }: { e: EntityDoc }) {
  const actions = useActions();
  return (
    <div className="insp-row">
      <label>{t('inspector.name')}</label>
      <TextInput value={e.name} label={t('inspector.name')} onCommit={(name) => actions.edit([{ op: 'rename', entity: e.id, name }])} />
    </div>
  );
}

function TransformSection({ e }: { e: EntityDoc }) {
  const actions = useActions();
  const tr = e.transform;
  const set = (patch: { position?: number[]; rotation?: number[]; scale?: number[] }, label: string) =>
    actions.edit([{ op: 'setTransform', entity: e.id, ...patch }], label);
  const euler = quatToEuler(tr.rotation as Quat).map((d) => Math.round(d * 1e6) / 1e6) as Vec3;
  return (
    <section className="insp-section">
      <h4>{t('inspector.transform')}</h4>
      <Vec3Row label={t('inspector.position')} unit="m" value={tr.position as Vec3} onCommit={(v) => set({ position: v }, t('inspector.position'))} />
      <Vec3Row label={t('inspector.rotation')} unit="°" value={euler} onCommit={(v) => set({ rotation: eulerToQuat(v) }, t('inspector.rotation'))} />
      <Vec3Row label={t('inspector.scale')} value={tr.scale as Vec3} min={1e-9} onCommit={(v) => set({ scale: v }, t('inspector.scale'))} />
    </section>
  );
}

/** 形と中身から計算した質量 (または質量の指定から逆算した密度) の表示 (設計 04 §4.2)。 */
function MassReadout({ e, value }: { e: EntityDoc; value: Record<string, unknown> }) {
  const info = massInfo(e.components.Shape as ShapeDoc | undefined, value as { density?: number; mass?: number | null }, e.transform.scale);
  const fmt = (v: number | null) => (v === null ? '—' : Number.isFinite(v) ? v.toPrecision(4) : '∞');
  return (
    <div className="insp-row" data-testid="mass-readout">
      {info.derived === 'mass' ? t('inspector.massDerived', { v: fmt(info.mass) }) : t('inspector.densityDerived', { v: fmt(info.density) })}
    </div>
  );
}

function ComponentSection({ e, schema, value }: { e: EntityDoc; schema: ComponentSchemaInfo; value: Record<string, unknown> }) {
  const actions = useActions();
  const presets = useSceneStore((s) => s.presets);
  const presetSource = useSceneStore((s) => s.presetSource);
  const commit = (key: string, v: unknown, label: string) => {
    const next = { ...value };
    if (v === null || v === undefined) delete next[key];
    else next[key] = v;
    actions.edit([{ op: 'setComponent', entity: e.id, component: schema.name, value: next }], `${schema.displayName}: ${label}`);
  };
  return (
    <section className="insp-section" data-testid={`component-${schema.name}`}>
      <h4>
        {schema.displayName}
        <button
          className="remove"
          title={t('inspector.removeComponent')}
          aria-label={t('inspector.removeComponentOf', { name: schema.displayName })}
          onClick={() => actions.edit([{ op: 'setComponent', entity: e.id, component: schema.name, value: null }], t('inspector.removeComponentOf', { name: schema.displayName }))}
        >
          ×
        </button>
      </h4>
      {schema.name === 'PhysicalMaterial' && <MassReadout e={e} value={value} />}
      {schema.name === 'PhysicalMaterial' && presets.length > 0 && (
        <div className="insp-row">
          <label>{t('inspector.preset')}</label>
          <select
            aria-label={t('inspector.preset')}
            title={presetSource}
            value=""
            onChange={(ev) => {
              const p = presets.find((x) => x.key === ev.target.value);
              if (!p) return;
              const ops = [{ op: 'setComponent', entity: e.id, component: 'PhysicalMaterial', value: { ...value, ...(p.physical as object) } }];
              const mat = e.components.Material as Record<string, unknown> | undefined;
              if (mat) ops.push({ op: 'setComponent', entity: e.id, component: 'Material', value: { ...mat, baseColor: p.baseColor } });
              actions.edit(ops, t('inspector.presetApplied', { name: p.displayName }));
            }}
          >
            <option value="">{t('inspector.presetChoose')}</option>
            {presets.map((p) => (
              <option key={p.key} value={p.key} title={p.note}>
                {p.displayName}
              </option>
            ))}
          </select>
        </div>
      )}
      {schema.fields.map((f) => (
        <FieldRow key={f.key} field={f} scope={schema.name} value={value[f.key]} onCommit={(v) => commit(f.key, v, f.displayName)} />
      ))}
    </section>
  );
}

function FieldRow({ field: f, value, onCommit, scope = '' }: { field: FieldInfo; value: unknown; onCommit: (v: unknown) => void; scope?: string }) {
  const label = (
    <label title={f.description ?? undefined}>
      {f.displayName}
      {f.unit && <span className="unit"> [{f.unit}]</span>}
    </label>
  );
  let input: React.ReactNode;
  switch (f.kind) {
    case 'boolean':
      input = <input type="checkbox" aria-label={f.displayName} checked={!!value} onChange={(e) => onCommit(e.target.checked)} />;
      break;
    case 'enum':
      input = (
        <select aria-label={f.displayName} value={String(value ?? f.default ?? '')} onChange={(e) => onCommit(e.target.value)}>
          {(f.enumValues ?? []).map((v) => (
            <option key={v} value={v}>
              {tOr(`enum.${scope}.${f.key}.${v}`, tOr(`shape.${v}`, v))}
            </option>
          ))}
        </select>
      );
      break;
    case 'vector3':
      input = <Vec3Inputs label={f.displayName} value={(value as Vec3) ?? (f.default as Vec3) ?? [0, 0, 0]} min={f.min} max={f.max} onCommit={onCommit} />;
      break;
    case 'color':
      input = (
        <input
          type="color"
          aria-label={f.displayName}
          value={toHex((value as number[]) ?? (f.default as number[]) ?? [0, 0, 0])}
          onChange={(e) => onCommit(fromHex(e.target.value))}
        />
      );
      break;
    case 'text':
    case 'reference':
      input = <TextInput label={f.displayName} value={String(value ?? '')} onCommit={(v) => onCommit(v === '' ? null : v)} />;
      break;
    default:
      input = (
        <NumberInput
          label={f.displayName}
          value={typeof value === 'number' ? value : null}
          optional={f.default == null}
          integer={f.kind === 'integer'}
          min={f.min}
          max={f.max}
          onCommit={onCommit}
        />
      );
  }
  return (
    <div className="insp-row" data-testid={`field-${f.key}`}>
      {label}
      {input}
    </div>
  );
}

function UnknownSection({ e, name, value }: { e: EntityDoc; name: string; value: unknown }) {
  const actions = useActions();
  return (
    <section className="insp-section">
      <h4>
        {name}
        <button className="remove" aria-label={t('inspector.removeComponentOf', { name })} onClick={() => actions.edit([{ op: 'setComponent', entity: e.id, component: name, value: null }])}>
          ×
        </button>
      </h4>
      <p className="muted">{t('inspector.unknownComponent')}</p>
      <pre className="json">{JSON.stringify(value, null, 1)}</pre>
    </section>
  );
}

function AddComponent({ e, schemas }: { e: EntityDoc; schemas: ComponentSchemaInfo[] }) {
  const actions = useActions();
  const missing = schemas.filter((s) => s.name !== RENDER_SCHEMA && !(s.name in e.components));
  if (missing.length === 0) return null;
  return (
    <div className="insp-row">
      <select
        aria-label={t('inspector.addComponent')}
        value=""
        onChange={(ev) => {
          const s = schemas.find((x) => x.name === ev.target.value);
          if (s) actions.edit([{ op: 'setComponent', entity: e.id, component: s.name, value: s.defaultValue }], t('inspector.addComponentOf', { name: s.displayName }));
        }}
      >
        <option value="">{t('inspector.addComponent')}</option>
        {missing.map((s) => (
          <option key={s.name} value={s.name}>
            {s.displayName}
          </option>
        ))}
      </select>
    </div>
  );
}

// ---- 入力欄 ----

function Vec3Row(p: { label: string; unit?: string; value: Vec3; min?: number | null; onCommit: (v: Vec3) => void }) {
  return (
    <div className="insp-row">
      <label>
        {p.label}
        {p.unit && <span className="unit"> [{p.unit}]</span>}
      </label>
      <Vec3Inputs label={p.label} value={p.value} min={p.min} onCommit={p.onCommit} />
    </div>
  );
}

function Vec3Inputs(p: { label: string; value: Vec3; min?: number | null; max?: number | null; onCommit: (v: Vec3) => void }) {
  return (
    <span className="vec3">
      {(['X', 'Y', 'Z'] as const).map((axis, i) => (
        <NumberInput
          key={axis}
          label={`${p.label} ${axis}`}
          value={p.value[i]}
          min={p.min}
          max={p.max}
          onCommit={(v) => {
            if (v === null) return;
            const next = [...p.value] as Vec3;
            next[i] = v as number;
            p.onCommit(next);
          }}
        />
      ))}
    </span>
  );
}

/** 数値の入力。確定時に範囲に収める。optional なら空欄で null (値なし)。 */
export function NumberInput(p: {
  label: string;
  value: number | null;
  optional?: boolean;
  integer?: boolean;
  min?: number | null;
  max?: number | null;
  onCommit: (v: number | null) => void;
}) {
  const shown = p.value === null ? '' : String(p.value);
  const [text, setText] = useState(shown);
  useEffect(() => setText(shown), [shown]);
  const commit = () => {
    const s = text.trim();
    if (s === '') {
      if (p.optional) {
        if (p.value !== null) p.onCommit(null);
      } else setText(shown);
      return;
    }
    let v = Number(s);
    if (!Number.isFinite(v)) {
      setText(shown);
      return;
    }
    if (p.integer) v = Math.round(v);
    if (p.min != null) v = Math.max(p.min, v);
    if (p.max != null) v = Math.min(p.max, v);
    setText(String(v));
    if (v !== p.value) p.onCommit(v);
  };
  return (
    <input
      className="num"
      inputMode="decimal"
      aria-label={p.label}
      value={text}
      placeholder={p.optional ? t('inspector.auto') : undefined}
      onChange={(e) => setText(e.target.value)}
      onBlur={commit}
      onKeyDown={(e) => {
        if (e.key === 'Enter') (e.target as HTMLInputElement).blur();
        if (e.key === 'Escape') setText(shown);
      }}
    />
  );
}

function TextInput(p: { label: string; value: string; onCommit: (v: string) => void }) {
  const [text, setText] = useState(p.value);
  useEffect(() => setText(p.value), [p.value]);
  return (
    <input
      aria-label={p.label}
      value={text}
      onChange={(e) => setText(e.target.value)}
      onBlur={() => text !== p.value && p.onCommit(text)}
      onKeyDown={(e) => {
        if (e.key === 'Enter') (e.target as HTMLInputElement).blur();
        if (e.key === 'Escape') setText(p.value);
      }}
    />
  );
}

const toHex = (c: number[]) =>
  '#' + c.slice(0, 3).map((x) => Math.round(Math.min(1, Math.max(0, x)) * 255).toString(16).padStart(2, '0')).join('');
const fromHex = (h: string) => [1, 3, 5].map((i) => Math.round((parseInt(h.slice(i, i + 2), 16) / 255) * 1000) / 1000);
