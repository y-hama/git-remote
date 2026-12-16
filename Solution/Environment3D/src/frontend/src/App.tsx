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
