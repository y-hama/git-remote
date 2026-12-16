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
import { Placeholder } from './panels/Placeholder';
import { SceneView } from './panels/SceneView';
import { Toolbar } from './panels/Toolbar';
import { bindConnection } from './store/bind';
import './styles/theme.css';

const components: Record<string, FunctionComponent<IDockviewPanelProps>> = {
  scene: () => <SceneView />,
  hierarchy: () => <Placeholder stage="S03" testId="panel-hierarchy" />,
  inspector: () => <Placeholder stage="S03" testId="panel-inspector" />,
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
      if (!(e.ctrlKey || e.metaKey) || isTextInput(e.target)) return;
      const k = e.key.toLowerCase();
      if (k === 'z' && !e.shiftKey) actions.undo();
      else if (k === 'y' || (k === 'z' && e.shiftKey)) actions.redo();
      else return;
      e.preventDefault();
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [actions]);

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
