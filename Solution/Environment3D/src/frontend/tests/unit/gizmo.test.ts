import { expect, test } from 'vitest';
import { fromPose, type Camera, type Vec3 } from '../../src/viewport/camera';
import {
  beginDrag, compose, dragTo, project, qaxis, rayDirection, relative, rotate, type Xform,
} from '../../src/viewport/gizmoMath';
import { useSceneStore } from '../../src/store/sceneStore';

const close = (a: number[], b: number[], eps = 1e-9) => a.forEach((v, i) => expect(Math.abs(v - b[i])).toBeLessThan(eps));
const cam: Camera = { ...fromPose([0, 2, 8], [0, 0, 0, 1], 50, 8), pitch: -0.2 };

test('親子の合成と逆変換が往復する', () => {
  const p: Xform = { position: [1, 2, 3], rotation: qaxis([0, 1, 0], 0.7), scale: [2, 2, 2] };
  const c: Xform = { position: [-4, 0.5, 1], rotation: qaxis([1, 0, 0], 0.3), scale: [1, 3, 1] };
  const r = relative(p, compose(p, c));
  close(r.position, c.position);
  close(r.rotation, c.rotation);
  close(r.scale, c.scale);
});

test('画面座標と光線は互いに逆 (バックエンドと同じ式)', () => {
  const p: Vec3 = [1.3, 0.4, -2];
  const uv = project(cam, p, 16 / 9)!;
  const d = rayDirection(cam, uv[0], uv[1], 16 / 9);
  const toP = [p[0] - cam.position[0], p[1] - cam.position[1], p[2] - cam.position[2]];
  const l = Math.hypot(...toP);
  close(d, toP.map((x) => x / l), 1e-12);
});

const world: Xform = { position: [0, 0, 0], rotation: [0, 0, 0, 1], scale: [1, 1, 1] };
const rayTo = (p: Vec3) => {
  const uv = project(cam, p, 1.5)!;
  return rayDirection(cam, uv[0], uv[1], 1.5);
};

test('軸の移動: 掴んだ点から画面上で動かした分だけ軸方向に動く、Ctrl で 0.1 刻み', () => {
  const s = beginDrag({ kind: 'axis', axis: 0 }, world, 'world', cam.position, rayTo([0.5, 0, 0]), 1, false)!;
  const moved = dragTo(s, cam.position, rayTo([1.73, 0, 0]), false);
  close(moved.position, [1.23, 0, 0], 1e-9);
  close(dragTo(s, cam.position, rayTo([1.73, 0, 0]), true).position, [1.2, 0, 0], 1e-12);
});

test('平面の移動と回転の輪', () => {
  const s = beginDrag({ kind: 'plane', axis: 1 }, world, 'world', cam.position, rayTo([0.3, 0, 0.3]), 1, false)!;
  close(dragTo(s, cam.position, rayTo([1.3, 0, -0.7]), false).position, [1, 0, -1], 1e-9);
  // Y 軸周りに +X から -Z へ = +90°
  const r = beginDrag({ kind: 'ring', axis: 1 }, world, 'world', cam.position, rayTo([1, 0, 0]), 1, false)!;
  const out = dragTo(r, cam.position, rayTo([0, 0, -1]), false);
  close(rotate(out.rotation, [1, 0, 0]), [0, 0, -1], 1e-9);
  const snapped = dragTo(r, cam.position, rayTo([Math.cos(0.3), 0, -Math.sin(0.3)]), true);   // 17° → 15°
  close(rotate(snapped.rotation, [1, 0, 0]), [Math.cos(Math.PI / 12), 0, -Math.sin(Math.PI / 12)], 1e-9);
});

test('拡大: 箱は 1 軸、球は一様', () => {
  const sBox = beginDrag({ kind: 'scale', axis: 0 }, world, 'world', cam.position, rayTo([1, 0, 0]), 1, true)!;
  close(dragTo(sBox, cam.position, rayTo([2, 0, 0]), false).scale, [2, 1, 1], 1e-9);
  const sBall = beginDrag({ kind: 'scale', axis: 0 }, world, 'world', cam.position, rayTo([1, 0, 0]), 1, false)!;
  close(dragTo(sBall, cam.position, rayTo([2, 0, 0]), false).scale, [2, 2, 2], 1e-9);
});

test('選択: クリックで置き換え、Ctrl で追加/解除、何もない所で解除', () => {
  const s = useSceneStore.getState();
  s.select([]);
  s.applyPick(1, false);
  s.applyPick(2, true);
  expect(useSceneStore.getState().selection).toEqual([1, 2]);
  s.applyPick(1, true);
  expect(useSceneStore.getState().selection).toEqual([2]);
  s.applyPick(null, true);
  expect(useSceneStore.getState().selection).toEqual([2]);
  s.applyPick(null, false);
  expect(useSceneStore.getState().selection).toEqual([]);
});

import { eulerToQuat, quatToEuler } from '../../src/viewport/euler';

test('オイラー角 (Z→X→Y) と四元数の往復', () => {
  for (const e of [[10, 20, 30], [-45, 170, 5], [0, 90, 0], [89, -30, 60]] as [number, number, number][]) {
    close(quatToEuler(eulerToQuat(e)), e, 1e-7);
  }
  // Y 90° は +X を -Z へ回す
  close(rotate(eulerToQuat([0, 90, 0]), [1, 0, 0]), [0, 0, -1], 1e-12);
  // 順序の確認: q = qy qx qz
  const q = eulerToQuat([30, 40, 50]);
  const v: [number, number, number] = [0.3, -0.5, 0.8];
  close(rotate(q, v), rotate(qaxis([0, 1, 0], (40 * Math.PI) / 180), rotate(qaxis([1, 0, 0], (30 * Math.PI) / 180), rotate(qaxis([0, 0, 1], (50 * Math.PI) / 180), v))), 1e-12);
});
