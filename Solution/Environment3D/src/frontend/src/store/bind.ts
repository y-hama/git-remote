import type { Connection } from '../net/connection';
import { useDiagStore } from './diagStore';
import { useSceneStore } from './sceneStore';
import { useSimStore } from './simStore';

/** 接続のイベントを各ストアにつなぐ。解除関数を返す。 */
export function bindConnection(conn: Connection): () => void {
  const sim = useSimStore.getState();
  const diag = useDiagStore.getState();
  const offs = [
    conn.onState((c) => sim.setConnection(c)),
    conn.on('session.welcome', (w) => {
      sim.setWelcome(w);
      sim.setTransport(conn.preferredTransport === 'shared' && w.transports.includes('shared') ? 'shared' : 'webSocket');
    }),
    conn.on('sim.status', (s) => sim.setStatus(s)),
    conn.on('export.status', (s) => sim.setExportStatus(s)),
    conn.on('sequence.status', (s) => sim.setSequenceStatus(s)),
    conn.on('sim.snapshots', (s) => sim.setSnapshots(s)),
    conn.on('sim.csv', (s) => sim.setCsvStatus(s)),
    conn.on('sim.recompute', (s) => sim.setRecompute(s)),
    conn.on('view.quantity', (q) => sim.setQuantity(q)),
    conn.on('camera.state', (c) => sim.setServerCamera(c)),
    conn.on('error', (e) => sim.setError(e.message)),
    conn.on('ack', () => sim.setError(null)),
    conn.on('diag.event', (d) => diag.addEvent(d)),
    conn.on('diag.series', (s) => diag.setSeries(s.series, s.noticeThreshold, s.warningThreshold)),
    conn.on('diag.approximations', (a) => diag.setApproximations(a.items)),
    conn.on('scene.state', (s) => useSceneStore.getState().setState(s)),
    conn.on('scene.schemas', (s) => useSceneStore.getState().setSchemas(s)),
    conn.on('scene.files', (f) => useSceneStore.getState().setFiles(f.files)),
    conn.on('scene.picked', (p) => useSceneStore.getState().applyPick(p.entity ?? null, p.additive)),
  ];
  return () => offs.forEach((o) => o());
}
