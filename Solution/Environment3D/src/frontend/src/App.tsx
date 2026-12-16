import { useEffect, useRef } from 'react';
import { Connection } from './net/connection';
import type { SimStatusKind } from './net/protocol.gen';
import { bindConnection, useAppStore } from './state/store';

const statusLabel: Record<SimStatusKind, string> = {
  empty: '未読込',
  ready: '準備完了',
  running: '実行中',
  paused: '一時停止',
  faulted: 'エラー停止',
  exporting: '書き出し中',
  recomputing: '精密再計算中',
};

const connectionLabel = { connecting: '接続中…', open: '接続済み', closed: '未接続' } as const;

/** S01 の最小画面: 接続状態とシミュレーション状態、基本操作のボタン。 */
export function App({ connection }: { connection?: Connection }) {
  const connRef = useRef<Connection | null>(null);
  const conn = useAppStore((s) => s.connection);
  const status = useAppStore((s) => s.status);
  const welcome = useAppStore((s) => s.welcome);
  const lastError = useAppStore((s) => s.lastError);
  const diagnostics = useAppStore((s) => s.diagnostics);

  useEffect(() => {
    const c = connection ?? new Connection(Connection.defaultUrl());
    connRef.current = c;
    const unbind = bindConnection(c);
    if (!connection) c.connect();
    return () => {
      unbind();
      if (!connection) c.dispose();
    };
  }, [connection]);

  const send = (type: 'sim.play' | 'sim.pause' | 'sim.reset') => connRef.current?.send(type, {});
  const step = () => connRef.current?.send('sim.step', { count: 1 });
  const s = status?.status;
  const open = conn === 'open';

  return (
    <main style={{ fontFamily: 'system-ui, sans-serif', padding: 16 }}>
      <h1>Environment3D</h1>
      <p>
        接続: <span data-testid="connection">{connectionLabel[conn]}</span>
        {welcome && (
          <span data-testid="device">
            {' '}
            / デバイス: {welcome.deviceKind} {welcome.deviceName}
          </span>
        )}
      </p>
      <p>
        状態: <span data-testid="sim-status">{s ? statusLabel[s] : '—'}</span>
        {status && (
          <>
            {' '}
            / ステップ <span data-testid="sim-step">{status.step}</span> / 時刻 {status.time.toFixed(3)} s / 時間倍率{' '}
            {status.effectiveTimeScale.toFixed(2)}
            {status.tooHeavy && <strong> (シーンが重すぎます)</strong>}
          </>
        )}
      </p>
      {status?.faultMessage && <p role="alert">エラー: {status.faultMessage}</p>}
      <div>
        <button onClick={() => send('sim.play')} disabled={!open || !(s === 'ready' || s === 'paused')}>
          再生
        </button>{' '}
        <button onClick={() => send('sim.pause')} disabled={!open || s !== 'running'}>
          一時停止
        </button>{' '}
        <button onClick={step} disabled={!open || !(s === 'ready' || s === 'paused')}>
          1 ステップ
        </button>{' '}
        <button onClick={() => send('sim.reset')} disabled={!open || s === undefined || s === 'empty'}>
          リセット
        </button>
      </div>
      {lastError && <p role="alert">操作エラー: {lastError}</p>}
      {diagnostics.length > 0 && (
        <ul data-testid="diagnostics">
          {diagnostics.slice(-10).map((d, i) => (
            <li key={i}>
              [{d.severity}] {d.message}
            </li>
          ))}
        </ul>
      )}
    </main>
  );
}
