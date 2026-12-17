import { act, fireEvent, render, screen } from '@testing-library/react';
import { expect, test, vi } from 'vitest';
import { ActionsContext, confirmEditIfPaused, type Actions } from '../../src/actions';
import { Toolbar } from '../../src/panels/Toolbar';
import { useSceneStore } from '../../src/store/sceneStore';
import { useSimStore } from '../../src/store/simStore';
import type { SceneState, SimStatus } from '../../src/net/protocol.gen';

const ent = (id: number, parent: number | null = null) => ({
  id, name: `e${id}`, parent, visible: true,
  transform: { position: [0, 0, 0], rotation: [0, 0, 0, 1], scale: [1, 1, 1] }, components: {},
});

const state = (ids: number[], extra: Partial<SceneState> = {}): SceneState => ({
  scene: { entities: ids.map((i) => ent(i)) }, version: 1, canUndo: true, canRedo: false,
  undoLabel: '追加: e1', redoLabel: null, dirty: true, created: [], path: null, name: null, ...extra,
});

const status = (s: SimStatus['status']) => ({ status: s }) as SimStatus;

test('scene.state: 作られたものを選択し、消えたものは選択から外す', () => {
  const st = useSceneStore.getState();
  st.setState(state([1, 2], { created: [2] }));
  expect(useSceneStore.getState().selection).toEqual([2]);
  useSceneStore.getState().select([1, 2]);
  st.setState(state([1]));
  expect(useSceneStore.getState().selection).toEqual([1]);
});

test('一時停止中の編集は確認する', () => {
  const confirm = vi.fn(() => false);
  useSimStore.getState().setStatus(status('ready'));
  expect(confirmEditIfPaused(confirm)).toBe(true);
  expect(confirm).not.toHaveBeenCalled();
  useSimStore.getState().setStatus(status('paused'));
  expect(confirmEditIfPaused(confirm)).toBe(false);
  expect(confirm).toHaveBeenCalledOnce();
});

test('ツールバーの元に戻す/やり直しは履歴と状態に従って有効になる', () => {
  const actions = { undo: vi.fn(), redo: vi.fn() } as unknown as Actions;
  useSimStore.getState().setConnection('open');
  useSimStore.getState().setStatus(status('ready'));
  render(
    <ActionsContext.Provider value={actions}>
      <Toolbar onResetLayout={() => {}} />
    </ActionsContext.Provider>,
  );
  act(() => useSceneStore.getState().setState(state([1], { canUndo: true, canRedo: false })));
  const undo = screen.getByRole('button', { name: '元に戻す' }) as HTMLButtonElement;
  const redo = screen.getByRole('button', { name: 'やり直し' }) as HTMLButtonElement;
  expect(undo.disabled).toBe(false);
  expect(redo.disabled).toBe(true);
  fireEvent.click(undo);
  expect(actions.undo).toHaveBeenCalledOnce();
  expect(screen.getByText(/元に戻す: 追加: e1/)).toBeTruthy();
  act(() => useSimStore.getState().setStatus(status('running')));
  expect(undo.disabled).toBe(true);
});
