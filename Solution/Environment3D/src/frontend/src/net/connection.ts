import {
  PROTOCOL_VERSION,
  type FrameTransport,
  type Envelope,
  type ToClientMessages,
  type ToClientType,
  type ToServerMessages,
  type ToServerType,
} from './protocol.gen';

export type ConnectionState = 'connecting' | 'open' | 'closed';

type Handler<K extends ToClientType> = (payload: ToClientMessages[K], envelope: Envelope<ToClientMessages[K]>) => void;

/** バックエンドとの WebSocket 接続。切れたら自動で再接続する (設計 01 §9.1)。 */
export class Connection {
  private ws: WebSocket | null = null;
  private nextId = 1;
  private handlers = new Map<string, Set<(p: unknown, e: Envelope) => void>>();
  private stateListeners = new Set<(s: ConnectionState) => void>();
  private binaryListeners = new Set<(data: ArrayBuffer) => void>();
  private retryTimer: ReturnType<typeof setTimeout> | null = null;
  private disposed = false;
  state: ConnectionState = 'closed';

  constructor(
    private readonly url: string,
    private readonly socketFactory: (url: string) => WebSocket = (u) => new WebSocket(u),
    private readonly retryMs = 1000,
    /** 希望するフレームの転送路。Windows ホスト (WebView2) では共有メモリ。 */
    readonly preferredTransport: FrameTransport = 'webSocket',
  ) {}

  /** 配信元と同じホストの /ws に接続する URL。 */
  static defaultUrl(): string {
    const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
    return `${proto}//${location.host}/ws`;
  }

  connect(): void {
    if (this.disposed) return;
    this.setState('connecting');
    const ws = this.socketFactory(this.url);
    ws.binaryType = 'arraybuffer';
    this.ws = ws;
    ws.onopen = () => {
      this.setState('open');
      this.send('session.hello', { clientVersion: '0.1.0', preferredTransport: this.preferredTransport });
    };
    ws.onmessage = (ev: MessageEvent) => {
      if (typeof ev.data !== 'string') {
        if (ev.data instanceof ArrayBuffer) this.binaryListeners.forEach((l) => l(ev.data as ArrayBuffer));
        return;
      }
      let env: Envelope;
      try {
        env = JSON.parse(ev.data) as Envelope;
      } catch {
        return;
      }
      if (env.v !== PROTOCOL_VERSION) return;
      this.handlers.get(env.type)?.forEach((h) => h(env.payload, env));
    };
    ws.onclose = () => {
      this.ws = null;
      this.setState('closed');
      if (!this.disposed) this.retryTimer = setTimeout(() => this.connect(), this.retryMs);
    };
  }

  /** 送信して要求 id を返す。未接続なら null。 */
  send<K extends ToServerType>(type: K, payload: ToServerMessages[K]): string | null {
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) return null;
    const id = `c-${this.nextId++}`;
    const env: Envelope<ToServerMessages[K]> = { v: PROTOCOL_VERSION, type, id, payload };
    this.ws.send(JSON.stringify(env));
    return id;
  }

  on<K extends ToClientType>(type: K, handler: Handler<K>): () => void {
    let set = this.handlers.get(type);
    if (!set) this.handlers.set(type, (set = new Set()));
    const h = handler as (p: unknown, e: Envelope) => void;
    set.add(h);
    return () => set.delete(h);
  }

  /** バイナリメッセージ (WebSocket 転送路のフレーム) を受け取る。 */
  onBinary(listener: (data: ArrayBuffer) => void): () => void {
    this.binaryListeners.add(listener);
    return () => this.binaryListeners.delete(listener);
  }

  onState(listener: (s: ConnectionState) => void): () => void {
    this.stateListeners.add(listener);
    return () => this.stateListeners.delete(listener);
  }

  dispose(): void {
    this.disposed = true;
    if (this.retryTimer) clearTimeout(this.retryTimer);
    this.ws?.close();
  }

  private setState(s: ConnectionState) {
    this.state = s;
    this.stateListeners.forEach((l) => l(s));
  }
}
