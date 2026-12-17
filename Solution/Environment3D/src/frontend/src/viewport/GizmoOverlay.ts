import * as THREE from 'three';
import { rotation, type Camera, type Vec3 } from './camera';
import type { EntityDoc, SceneDoc } from '../store/sceneStore';
import {
  compose as composeXform,
  beginDrag, dragTo, gizmoAxes, parentWorld, project, rayDirection, relative, worldXform,
  type DragStart, type GizmoMode, type GizmoSpace, type Handle, type Xform,
} from './gizmoMath';

const AXIS_COLORS = [0xe05050, 0x50c050, 0x5080f0];
const HOVER = 0xffd040;
const OUTLINE = 0xff9a20;
const LIGHT = 0xffe070;
/** 光源の印をクリックで選べる距離 (画素)。 */
const LIGHT_PICK_PX = 12;
/** クリックとドラッグを分ける移動量 (画素)。 */
const CLICK_SLOP = 4;

export interface GizmoCallbacks {
  /** 何もない所のクリック → 画面座標で選ぶ。 */
  pick(u: number, v: number, additive: boolean): void;
  /** 光源の印のクリック → その光源を選ぶ (光源は形がないので描画では選べない)。 */
  select(id: number, additive: boolean): void;
  /** ドラッグ終了 → 局所の配置を確定する。 */
  commit(id: number, local: Xform, label: string): void;
}

/**
 * Scene ビューの上に重ねる three.js の層 (設計 03 §3〜4)。選択物の輪郭とギズモを描き、ドラッグを扱う。
 * 物体はカメラからの相対位置に置く (遠くでも単精度で崩れないように)。
 * ドラッグ中は輪郭とギズモだけを動かして即時に表示し、離したときに 1 回だけ編集を送る。
 */
export class GizmoOverlay {
  private readonly renderer: THREE.WebGLRenderer;
  private readonly scene3 = new THREE.Scene();
  private readonly cam3 = new THREE.PerspectiveCamera();
  private readonly outlines = new THREE.Group();
  private readonly gizmo = new THREE.Group();
  /** 光源の印 (常に表示。大きさは画面上で一定)。 */
  private readonly lights = new THREE.Group();
  private readonly handles: THREE.Mesh[] = [];
  private readonly raycaster = new THREE.Raycaster();
  private sceneDoc: SceneDoc | null = null;
  private selection: number[] = [];
  private mode: GizmoMode = 'translate';
  private space: GizmoSpace = 'world';
  private lastCam: Camera | null = null;
  private dirty = true;
  private raf = 0;
  private drag: (DragStart & { id: number; preview: Xform }) | null = null;
  private down: { x: number; y: number; additive: boolean } | null = null;
  private hover: THREE.Mesh | null = null;
  private readonly offs: (() => void)[] = [];

  constructor(
    private readonly canvas: HTMLCanvasElement,
    private readonly getCamera: () => Camera | null,
    private readonly cb: GizmoCallbacks,
  ) {
    this.renderer = new THREE.WebGLRenderer({ canvas, alpha: true, antialias: true });
    this.renderer.setClearColor(0x000000, 0);
    this.scene3.add(this.outlines, this.lights, this.gizmo);
    const on = <K extends keyof HTMLElementEventMap>(t: K, h: (e: HTMLElementEventMap[K]) => void) => {
      canvas.addEventListener(t, h as EventListener);
      this.offs.push(() => canvas.removeEventListener(t, h as EventListener));
    };
    on('pointerdown', (e) => this.onDown(e));
    on('pointermove', (e) => this.onMove(e));
    on('pointerup', (e) => this.onUp(e));
    this.buildGizmo();
    const loop = () => {
      this.raf = requestAnimationFrame(loop);
      this.frame();
    };
    this.raf = requestAnimationFrame(loop);
  }

  setScene(scene: SceneDoc | null, selection: number[]) {
    this.sceneDoc = scene;
    this.selection = selection;
    if (this.drag && !selection.includes(this.drag.id)) this.drag = null;
    this.rebuildOutlines();
    this.dirty = true;
  }

  setMode(mode: GizmoMode) {
    if (this.mode === mode) return;
    this.mode = mode;
    this.buildGizmo();
    this.dirty = true;
  }

  setSpace(space: GizmoSpace) {
    this.space = space;
    this.dirty = true;
  }

  dispose() {
    cancelAnimationFrame(this.raf);
    this.offs.forEach((o) => o());
    this.renderer.dispose();
  }

  // ---- 表示 ----

  private primary(): EntityDoc | null {
    const id = this.selection[this.selection.length - 1];
    return this.sceneDoc?.entities.find((e) => e.id === id) ?? null;
  }

  private worldOf(e: EntityDoc): Xform {
    if (this.drag && this.drag.id === e.id) return this.drag.preview;
    if (this.drag && this.sceneDoc) {
      // ドラッグ中の物体の子孫も一緒に動かす
      const chain: EntityDoc[] = [];
      let cur: EntityDoc | undefined = e;
      while (cur && cur.id !== this.drag.id) {
        chain.push(cur);
        const pid: number | null | undefined = cur.parent;
        cur = pid == null ? undefined : this.sceneDoc.entities.find((x) => x.id === pid);
      }
      if (cur) {
        let t = this.drag.preview;
        for (let i = chain.length - 1; i >= 0; i--) {
          const c = chain[i];
          t = composeLocal(t, c);
        }
        return t;
      }
    }
    return worldXform(this.sceneDoc!, e);
  }

  private rebuildLights() {
    this.lights.children.forEach((c) => ((c as THREE.LineSegments).geometry as THREE.BufferGeometry).dispose());
    this.lights.clear();
    if (!this.sceneDoc) return;
    for (const e of this.sceneDoc.entities) {
      const l = e.components.Light as { kind?: string } | undefined;
      if (!l || e.visible === false) continue;
      const selected = this.selection.includes(e.id);
      const line = new THREE.LineSegments(lightGeometry(l.kind ?? 'directional'),
        new THREE.LineBasicMaterial({ color: selected ? OUTLINE : LIGHT, depthTest: false, transparent: true, opacity: 0.95 }));
      line.userData.id = e.id;
      line.renderOrder = 1;
      this.lights.add(line);
    }
  }

  /** 画面の点 (u, v) の近くにある光源の印 (最も近いもの)。 */
  private hitLight(cam: Camera, u: number, v: number): number | null {
    if (!this.sceneDoc) return null;
    const w = this.canvas.clientWidth, h = this.canvas.clientHeight;
    let best: number | null = null;
    let bestD = LIGHT_PICK_PX;
    for (const line of this.lights.children) {
      const e = this.sceneDoc.entities.find((x) => x.id === line.userData.id);
      if (!e) continue;
      const pp = project(cam, this.worldOf(e).position, this.aspect());
      if (!pp) continue;
      const d = Math.hypot((pp[0] - u) * w, (pp[1] - v) * h);
      if (d < bestD) (bestD = d), (best = e.id);
    }
    return best;
  }

  private rebuildOutlines() {
    this.rebuildLights();
    this.outlines.children.forEach((c) => ((c as THREE.LineSegments).geometry as THREE.BufferGeometry).dispose());
    this.outlines.clear();
    if (!this.sceneDoc) return;
    // 選択物とその子孫の輪郭
    const ids = new Set(this.selection);
    let grew = true;
    while (grew) {
      grew = false;
      for (const e of this.sceneDoc.entities) if (e.parent != null && ids.has(e.parent) && !ids.has(e.id)) (ids.add(e.id), (grew = true));
    }
    for (const e of this.sceneDoc.entities) {
      if (!ids.has(e.id)) continue;
      const geo = outlineGeometry(e);
      if (!geo) continue;
      const line = new THREE.LineSegments(geo, new THREE.LineBasicMaterial({ color: OUTLINE, depthTest: false, transparent: true, opacity: 0.9 }));
      line.userData.id = e.id;
      line.renderOrder = 1;
      this.outlines.add(line);
    }
  }

  private buildGizmo() {
    this.gizmo.clear();
    this.handles.length = 0;
    const mat = (color: number, opacity = 1) =>
      new THREE.MeshBasicMaterial({ color, depthTest: false, transparent: true, opacity, side: THREE.DoubleSide });
    const pickMat = new THREE.MeshBasicMaterial({ transparent: true, opacity: 0, depthTest: false, depthWrite: false });
    const add = (vis: THREE.Mesh[], pick: THREE.Mesh, handle: Handle, color: number) => {
      pick.userData = { handle, visuals: vis, color };
      vis.forEach((v) => (v.renderOrder = 2));
      this.gizmo.add(...vis, pick);
      this.handles.push(pick);
    };
    const orient = (o: THREE.Object3D, axis: number) => {
      // 既定は +Y 向き
      if (axis === 0) o.rotation.z = -Math.PI / 2;
      if (axis === 2) o.rotation.x = Math.PI / 2;
    };
    for (let a = 0; a < 3; a++) {
      const color = AXIS_COLORS[a];
      if (this.mode === 'translate' || this.mode === 'scale') {
        const shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.85).translate(0, 0.425, 0), mat(color));
        const tip = this.mode === 'translate'
          ? new THREE.Mesh(new THREE.ConeGeometry(0.06, 0.18).translate(0, 0.93, 0), mat(color))
          : new THREE.Mesh(new THREE.BoxGeometry(0.1, 0.1, 0.1).translate(0, 0.9, 0), mat(color));
        const pick = new THREE.Mesh(new THREE.CylinderGeometry(0.07, 0.07, 1).translate(0, 0.5, 0), pickMat);
        [shaft, tip, pick].forEach((o) => orient(o, a));
        add([shaft, tip], pick, this.mode === 'translate' ? { kind: 'axis', axis: a } : { kind: 'scale', axis: a }, color);
      }
      if (this.mode === 'translate') {
        // 法線が軸 a の平面 (他の 2 軸の間の小さな正方形)
        const quad = new THREE.Mesh(new THREE.PlaneGeometry(0.22, 0.22).translate(0.25, 0.25, 0), mat(color, 0.35));
        if (a === 0) quad.rotation.y = -Math.PI / 2;   // YZ 平面
        if (a === 1) quad.rotation.x = Math.PI / 2;    // XZ 平面
        const pick = new THREE.Mesh(quad.geometry, pickMat);
        pick.rotation.copy(quad.rotation);
        add([quad], pick, { kind: 'plane', axis: a }, color);
      }
      if (this.mode === 'rotate') {
        const ring = new THREE.Mesh(new THREE.TorusGeometry(0.9, 0.012, 6, 64), mat(color));
        const pick = new THREE.Mesh(new THREE.TorusGeometry(0.9, 0.07, 6, 48), pickMat);
        // トーラスは既定で XY 平面 (法線 Z)
        for (const o of [ring, pick]) {
          if (a === 0) o.rotation.y = Math.PI / 2;
          if (a === 1) o.rotation.x = Math.PI / 2;
        }
        add([ring], pick, { kind: 'ring', axis: a }, color);
      }
    }
    if (this.mode === 'scale') {
      const c = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.14, 0.14), mat(0xdddddd));
      add([c], new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.2, 0.2), pickMat), { kind: 'uniform' }, 0xdddddd);
    }
  }

  /** ギズモの見かけの大きさ (画面の高さのおよそ 1/7)。 */
  private gizmoSize(cam: Camera, at: Vec3): number {
    const d = Math.hypot(at[0] - cam.position[0], at[1] - cam.position[1], at[2] - cam.position[2]);
    return Math.max(d, 1e-12) * Math.tan((cam.fovYDeg * Math.PI) / 360) * 0.28;
  }

  private aspect() {
    return this.canvas.clientWidth / Math.max(1, this.canvas.clientHeight);
  }

  private frame() {
    const cam = this.getCamera();
    const w = Math.max(1, Math.round(this.canvas.clientWidth * devicePixelRatio));
    const h = Math.max(1, Math.round(this.canvas.clientHeight * devicePixelRatio));
    if (this.canvas.width !== w || this.canvas.height !== h) {
      this.renderer.setSize(w, h, false);
      this.dirty = true;
    }
    if (!cam || (cam === this.lastCam && !this.dirty)) return;
    this.lastCam = cam;
    this.dirty = false;
    const origin = cam.position;
    const rel = (p: Vec3) => new THREE.Vector3(p[0] - origin[0], p[1] - origin[1], p[2] - origin[2]);
    this.cam3.position.set(0, 0, 0);
    this.cam3.quaternion.set(...rotation(cam));
    this.cam3.fov = cam.fovYDeg;
    this.cam3.aspect = this.aspect();
    this.cam3.near = cam.distance * 1e-4;
    this.cam3.far = cam.distance * 1e5;
    this.cam3.updateProjectionMatrix();

    for (const line of this.outlines.children) {
      const e = this.sceneDoc?.entities.find((x) => x.id === line.userData.id);
      if (!e) continue;
      const t = this.worldOf(e);
      line.position.copy(rel(t.position));
      line.quaternion.set(...t.rotation);
      line.scale.set(...t.scale);
    }

    for (const line of this.lights.children) {
      const e = this.sceneDoc?.entities.find((x) => x.id === line.userData.id);
      if (!e) continue;
      const t = this.worldOf(e);
      line.position.copy(rel(t.position));
      line.quaternion.set(...t.rotation);
      line.scale.setScalar(this.gizmoSize(cam, t.position) * 0.35);
    }

    const p = this.primary();
    this.gizmo.visible = !!p;
    if (p) {
      const t = this.worldOf(p);
      const size = this.gizmoSize(cam, t.position);
      this.gizmo.position.copy(rel(t.position));
      const local = this.space === 'local' || this.mode === 'scale';
      if (local) this.gizmo.quaternion.set(...t.rotation);
      else this.gizmo.quaternion.identity();
      this.gizmo.scale.setScalar(size);
      // 自動テスト用: X 軸の取っ手の画面座標
      const axes = gizmoAxes(t, local ? 'local' : 'world');
      const tip = project(cam, [t.position[0] + axes[0][0] * size * 0.8, t.position[1] + axes[0][1] * size * 0.8, t.position[2] + axes[0][2] * size * 0.8], this.aspect());
      this.canvas.dataset.xHandle = tip ? `${tip[0]},${tip[1]}` : '';
    } else {
      this.canvas.dataset.xHandle = '';
    }
    this.renderer.render(this.scene3, this.cam3);
  }

  // ---- 操作 ----

  private uv(e: PointerEvent): [number, number] {
    const r = this.canvas.getBoundingClientRect();
    return [(e.clientX - r.left) / r.width, (e.clientY - r.top) / r.height];
  }

  private hitHandle(cam: Camera, u: number, v: number): THREE.Mesh | null {
    if (!this.gizmo.visible) return null;
    const d = rayDirection(cam, u, v, this.aspect());
    this.raycaster.set(new THREE.Vector3(0, 0, 0), new THREE.Vector3(...d));
    this.gizmo.updateMatrixWorld(true);
    const hits = this.raycaster.intersectObjects(this.handles, false);
    return (hits[0]?.object as THREE.Mesh) ?? null;
  }

  private setHover(m: THREE.Mesh | null) {
    if (this.hover === m) return;
    const paint = (h: THREE.Mesh | null, c: number | null) =>
      h?.userData.visuals.forEach((v: THREE.Mesh) => (v.material as THREE.MeshBasicMaterial).color.setHex(c ?? h.userData.color));
    paint(this.hover, null);
    this.hover = m;
    paint(m, HOVER);
    this.dirty = true;
  }

  private onDown(e: PointerEvent) {
    if (e.button !== 0 || e.altKey) return;
    const cam = this.getCamera();
    if (!cam) return;
    const [u, v] = this.uv(e);
    const hit = this.hitHandle(cam, u, v);
    const p = this.primary();
    if (hit && p && this.sceneDoc) {
      const world = worldXform(this.sceneDoc, p);
      const kind = (p.components.Shape as { kind?: string } | undefined)?.kind ?? '';
      const start = beginDrag(hit.userData.handle as Handle, world, this.space, cam.position, rayDirection(cam, u, v, this.aspect()),
        this.gizmoSize(cam, world.position), kind === 'box' || kind === 'mesh', [u, v]);
      if (start) {
        this.drag = { ...start, id: p.id, preview: world };
        this.canvas.setPointerCapture?.(e.pointerId);
        e.preventDefault();
        return;
      }
    }
    this.down = { x: e.clientX, y: e.clientY, additive: e.ctrlKey || e.metaKey || e.shiftKey };
  }

  private onMove(e: PointerEvent) {
    const cam = this.getCamera();
    if (!cam) return;
    const [u, v] = this.uv(e);
    if (this.drag) {
      this.drag.preview = dragTo(this.drag, cam.position, rayDirection(cam, u, v, this.aspect()), e.ctrlKey || e.metaKey, undefined, [u, v]);
      this.dirty = true;
      return;
    }
    if (e.buttons === 0) this.setHover(this.hitHandle(cam, u, v));
  }

  private onUp(e: PointerEvent) {
    if (this.drag) {
      const d = this.drag;
      this.drag = null;
      this.dirty = true;
      const p = this.sceneDoc?.entities.find((x) => x.id === d.id);
      if (p && this.sceneDoc && !sameXform(d.preview, d.world)) {
        const local = relative(parentWorld(this.sceneDoc, p), d.preview);
        const label = this.mode === 'translate' ? '移動' : this.mode === 'rotate' ? '回転' : '拡大';
        this.cb.commit(d.id, local, `${label}: ${p.name}`);
        // 確定の返事 (scene.state) が来るまで、仮の位置を表示し続ける
        p.transform = { position: [...local.position], rotation: [...local.rotation], scale: [...local.scale] };
      }
      return;
    }
    if (this.down && e.button === 0) {
      const moved = Math.hypot(e.clientX - this.down.x, e.clientY - this.down.y);
      if (moved <= CLICK_SLOP) {
        const [u, v] = this.uv(e);
        const cam = this.getCamera();
        const light = cam ? this.hitLight(cam, u, v) : null;
        if (light != null) this.cb.select(light, this.down.additive);
        else this.cb.pick(u, v, this.down.additive);
      }
    }
    this.down = null;
  }
}

function sameXform(a: Xform, b: Xform) {
  const eq = (x: number[], y: number[]) => x.every((v, i) => v === y[i]);
  return eq(a.position, b.position) && eq(a.rotation, b.rotation) && eq(a.scale, b.scale);
}

function composeLocal(parent: Xform, e: EntityDoc): Xform {
  // gizmoMath.compose と同じ (循環参照を避けて直接呼ぶ)
  return composeXform(parent, { position: e.transform.position as Vec3, rotation: e.transform.rotation as [number, number, number, number], scale: e.transform.scale as Vec3 });
}


/** 光源の印 (局所座標、大きさ 1)。小さな星形と、光の向き (局所 -Y) の線。平行光源は平行な 3 本、スポットは円錐。 */
function lightGeometry(kind: string): THREE.BufferGeometry {
  const pts: number[] = [];
  const seg = (a: number[], b: number[]) => pts.push(...a, ...b);
  const r = 0.35;
  for (const d of [[1, 0, 0], [0, 1, 0], [0, 0, 1], [0.7, 0.7, 0], [0.7, -0.7, 0], [0, 0.7, 0.7], [0, 0.7, -0.7]])
    seg([-d[0] * r, -d[1] * r, -d[2] * r], [d[0] * r, d[1] * r, d[2] * r]);
  if (kind === 'directional') {
    for (const x of [-0.3, 0, 0.3]) seg([x, -0.5, 0], [x, -2, 0]);
    seg([-0.15, -1.75, 0], [0, -2, 0]); seg([0.15, -1.75, 0], [0, -2, 0]);
  } else if (kind === 'spot') {
    const n = 8;
    for (let i = 0; i < n; i++) {
      const a = (i / n) * Math.PI * 2, b = ((i + 1) / n) * Math.PI * 2;
      seg([Math.cos(a) * 0.8, -1.6, Math.sin(a) * 0.8], [Math.cos(b) * 0.8, -1.6, Math.sin(b) * 0.8]);
      if (i % 2 === 0) seg([0, 0, 0], [Math.cos(a) * 0.8, -1.6, Math.sin(a) * 0.8]);
    }
  } else if (kind === 'sphere') {
    const n = 16;
    for (let i = 0; i < n; i++) {
      const a = (i / n) * Math.PI * 2, b = ((i + 1) / n) * Math.PI * 2;
      seg([Math.cos(a) * 0.6, Math.sin(a) * 0.6, 0], [Math.cos(b) * 0.6, Math.sin(b) * 0.6, 0]);
      seg([Math.cos(a) * 0.6, 0, Math.sin(a) * 0.6], [Math.cos(b) * 0.6, 0, Math.sin(b) * 0.6]);
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3));
  return g;
}

/** 形状の輪郭 (局所座標、拡大前)。 */
function outlineGeometry(e: EntityDoc): THREE.BufferGeometry | null {
  const s = e.components.Shape as { kind?: string; radius?: number; halfExtents?: number[] | { x: number; y: number; z: number }; halfHeight?: number } | undefined;
  if (!s) return null;
  const r = s.radius ?? 0.5;
  const hh = s.halfHeight ?? 0.5;
  const he = Array.isArray(s.halfExtents) ? s.halfExtents : s.halfExtents ? [s.halfExtents.x, s.halfExtents.y, s.halfExtents.z] : [0.5, 0.5, 0.5];
  let g: THREE.BufferGeometry;
  switch (s.kind) {
    case 'sphere': g = new THREE.SphereGeometry(r, 16, 8); break;
    case 'box': g = new THREE.BoxGeometry(he[0] * 2, he[1] * 2, he[2] * 2); break;
    case 'cylinder': g = new THREE.CylinderGeometry(r, r, hh * 2, 24); break;
    case 'capsule': g = new THREE.CapsuleGeometry(r, hh * 2, 6, 16); break;
    case 'plane': g = new THREE.PlaneGeometry(10, 10, 10, 10).rotateX(-Math.PI / 2); break;
    default: g = new THREE.BoxGeometry(1, 1, 1);
  }
  const edges = new THREE.EdgesGeometry(g, s.kind === 'sphere' || s.kind === 'capsule' ? 1 : 20);
  g.dispose();
  return edges;
}
