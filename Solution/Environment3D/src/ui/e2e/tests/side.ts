import type { Page } from '@playwright/test';

/** もう 1 つの接続 (テスト用) でシーンを編集し、届いた scene.state を覚える。 */
export async function openSide(page: Page) {
  await page.evaluate(
    () =>
      new Promise<void>((resolve) => {
        const ws = new WebSocket(`ws://${location.host}/ws`);
        const w = window as unknown as { side: WebSocket; sideScene: unknown };
        w.side = ws;
        ws.onmessage = (m) => {
          if (typeof m.data !== 'string') return;
          const env = JSON.parse(m.data);
          if (env.type === 'scene.state') w.sideScene = env.payload.scene;
        };
        ws.onopen = () => {
          ws.send(JSON.stringify({ v: 1, type: 'session.hello', id: 's0', payload: { clientVersion: 'e2e', preferredTransport: 'webSocket' } }));
          resolve();
        };
      }),
  );
}

export const sideSend = (page: Page, type: string, payload: unknown) =>
  page.evaluate(([t, p]) => (window as unknown as { side: WebSocket }).side.send(JSON.stringify({ v: 1, type: t, id: 'side', payload: p })), [type, payload] as const);

export const entityX = (page: Page, name: string) =>
  page.evaluate((n) => {
    const s = (window as unknown as { sideScene?: { entities: { name: string; transform: { position: number[] } }[] } }).sideScene;
    return s?.entities.find((e) => e.name === n)?.transform.position[0] ?? null;
  }, name);


type SideEntity = { id: number; name: string; transform: { position: number[] }; components: Record<string, Record<string, unknown>> };

/** テスト用の接続が最後に受け取ったシーンの、名前で探したエンティティ。 */
export const sideEntity = (page: Page, name: string) =>
  page.evaluate((n) => {
    const s = (window as unknown as { sideScene?: { entities: SideEntity[] } }).sideScene;
    return s?.entities.find((e) => e.name === n) ?? null;
  }, name);
