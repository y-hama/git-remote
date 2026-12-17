import { DockviewReact, themeDark, type DockviewApi, type IDockviewPanelProps } from 'dockview-react';
import 'dockview-react/dist/styles/dockview.css';
import { useCallback, useEffect, useMemo, useRef, type FunctionComponent } from 'react';
import { ActionsContext, connectionActions } from './actions';
import { resetLayout, restoreLayout, saveLayout } from './layout/layout';
import { Connection } from './net/connection';
import { combinedFrameSource, FrameSourceContext, getWebViewBridge, sharedFrameSource, webSocketFrameSource } from './net/frameSource';
import { Approximations } from './panels/Approximations';
import { Console } from './panels/Console';
import { Graphs } from './panels/Graphs';
import { Hierarchy } from './panels/Hierarchy';
import { Inspector } from './panels/Inspector';
import { duplicate, removeSelected } from './panels/sceneOps';
import { fileCommands } from './panels/fileCommands';
import { t } from './i18n';
import { useSceneStore } from './store/sceneStore';
import { SceneView } from './panels/SceneView';
import { Toolbar } from './panels/Toolbar';
import { bindConnection } from './store/bind';
import './styles/theme.css';

const components: Record<string, FunctionComponent<IDockviewPanelProps>> = {
  scene: () => <SceneView />,
  hierarchy: () => <Hierarchy />,
  inspector: () => <Inspector />,
  console: () => <Console />,
  graphs: () => <Graphs />,
  approximations: () => <Approximations />,
};

/** 画面全体: ツールバー + ドッキングできるパネル群 (設計 02 §3.1)。 */
export function App({ connection }: { connection?: Connection }) {
  // WebView2 (Windows ホスト) の中なら共有メモリ転送路を希望する
  const bridge = useMemo(() => getWebViewBridge(), []);
  const conn = useMemo(
    () => connection ?? new Connection(Connection.defaultUrl(), undefined, undefined, bridge ? 'shared' : 'webSocket'),
    [connection, bridge],
  );
  const actions = useMemo(() => connectionActions(conn), [conn]);
  const frames = useMemo(
    () => (bridge ? combinedFrameSource(webSocketFrameSource(conn), sharedFrameSource(conn, bridge)) : webSocketFrameSource(conn)),
    [conn, bridge],
  );
  const apiRef = useRef<DockviewApi | null>(null);

  useEffect(() => {
    const unbind = bindConnection(conn);
    if (!connection) conn.connect();
    return () => {
      unbind();
      if (!connection) conn.dispose();
    };
  }, [conn, connection]);

  // 元に戻す/やり直しのショートカット (Unity と同じ)。入力欄の中では文字の取り消しを優先する
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (isTextInput(e.target)) return;
      const k = e.key.toLowerCase();
      const st = useSceneStore.getState();
      if (!(e.ctrlKey || e.metaKey)) {
        if (e.key === 'Delete') removeSelected(actions);
        else return;
      } else if (k === 's') (e.shiftKey ? fileCommands(actions).saveAs() : fileCommands(actions).save());
      else if (k === 'o') fileCommands(actions).open();
      else if (k === 'z' && !e.shiftKey) actions.undo();
      else if (k === 'y' || (k === 'z' && e.shiftKey)) actions.redo();
      else if (k === 'd') duplicate(actions, st.selection);
      else if (k === 'c') st.setClipboard([...st.selection]);
      else if (k === 'v') duplicate(actions, st.clipboard);
      else return;
      e.preventDefault();
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [actions]);

  // 題名にシーン名と未保存の印。ブラウザを閉じるときは未保存なら確認する
  const sceneName = useSceneStore((s) => s.name);
  const dirty = useSceneStore((s) => s.dirty);
  useEffect(() => {
    document.title = `${sceneName ?? t('file.untitled')}${dirty ? ' *' : ''} — Environment3D`;
    if (!dirty) return;
    const warn = (e: BeforeUnloadEvent) => e.preventDefault();
    window.addEventListener('beforeunload', warn);
    return () => window.removeEventListener('beforeunload', warn);
  }, [sceneName, dirty]);

  const onReady = useCallback((e: { api: DockviewApi }) => {
    apiRef.current = e.api;
    restoreLayout(e.api);
    e.api.onDidLayoutChange(() => saveLayout(e.api));
  }, []);

  return (
    <ActionsContext.Provider value={actions}>
      <FrameSourceContext.Provider value={frames}>
      <div className="app">
        <Toolbar onResetLayout={() => apiRef.current && resetLayout(apiRef.current)} />
        <div className="dock">
          <DockviewReact components={components} onReady={onReady} theme={themeDark} />
        </div>
      </div>
      </FrameSourceContext.Provider>
    </ActionsContext.Provider>
  );
}

function isTextInput(t: EventTarget | null): boolean {
  const el = t as HTMLElement | null;
  return !!el && (el.tagName === 'INPUT' || el.tagName === 'TEXTAREA' || el.isContentEditable);
}
