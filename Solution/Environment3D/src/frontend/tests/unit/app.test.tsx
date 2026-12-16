import { act, render, screen } from '@testing-library/react';
import { expect, test } from 'vitest';
import { App } from '../../src/App';
import { Connection } from '../../src/net/connection';

/** テスト用の偽 WebSocket。 */
class FakeSocket {
  static OPEN = 1;
  readyState = 0;
  binaryType = 'blob';
  sent: string[] = [];
  onopen: (() => void) | null = null;
  onmessage: ((e: { data: unknown }) => void) | null = null;
  onclose: (() => void) | null = null;
  send(s: string) {
    this.sent.push(s);
  }
  close() {
    this.onclose?.();
  }
  open() {
    this.readyState = 1;
    this.onopen?.();
  }
  receive(type: string, payload: unknown) {
    this.onmessage?.({ data: JSON.stringify({ v: 1, type, id: null, payload }) });
  }
}

test('接続状態と sim.status を表示し、再生ボタンで sim.play を送る', () => {
  (globalThis as unknown as { WebSocket: { OPEN: number } }).WebSocket = { OPEN: 1 };
  let sock: FakeSocket | null = null;
  const conn = new Connection('ws://x/ws', () => (sock = new FakeSocket()) as unknown as WebSocket, 1e9);
  render(<App connection={conn} />);
  expect(screen.getByTestId('connection').textContent).toBe('未接続');
  act(() => conn.connect());
  act(() => sock!.open());
  expect(screen.getByTestId('connection').textContent).toBe('接続済み');
  expect(JSON.parse(sock!.sent[0]).type).toBe('session.hello');
  act(() =>
    sock!.receive('sim.status', {
      status: 'ready', step: 0, time: 0, requestedTimeScale: 1, effectiveTimeScale: 1,
      tooHeavy: false, physicsStepsPerSecond: 0, renderFps: 0, faultMessage: null,
    }),
  );
  expect(screen.getByTestId('sim-status').textContent).toBe('準備完了');
  act(() => screen.getByText('再生').click());
  expect(JSON.parse(sock!.sent[1]).type).toBe('sim.play');
  conn.dispose();
});
