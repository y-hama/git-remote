import { confirmDiscard, type Actions } from '../actions';
import { useSceneStore } from '../store/sceneStore';
import { useSimStore } from '../store/simStore';

/** ファイルメニューの操作 (設計 03 §7)。Windows ホストでは標準ダイアログ、ブラウザでは scenes/ の一覧を使う。 */
export function fileCommands(actions: Actions) {
  const native = () => !!useSimStore.getState().welcome?.nativeFileDialogs;
  const dirty = () => useSceneStore.getState().dirty;
  return {
    newScene() {
      if (confirmDiscard(dirty())) actions.newScene();
    },
    open() {
      if (!confirmDiscard(dirty())) return;
      if (native()) actions.openDialog();
      else useSceneStore.getState().setDialog('open');
    },
    openPath(path: string) {
      if (confirmDiscard(dirty())) actions.openScene(path);
    },
    save() {
      if (useSceneStore.getState().path) actions.saveScene();
      else this.saveAs();
    },
    saveAs() {
      if (native()) actions.saveAsDialog();
      else useSceneStore.getState().setDialog('saveAs');
    },
  };
}
