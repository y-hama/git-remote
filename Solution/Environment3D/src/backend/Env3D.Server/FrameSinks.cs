using Env3D.Protocol;
using Env3D.Rendering;

namespace Env3D.Server;

/// <summary>
/// WebSocket のバイナリメッセージで送る転送路 (開発・テスト用)。3 面を使い回し、送信が終わった面を再利用する。
/// 共有メモリ版 (SharedBufferFrameSink) は Windows 専用で S02 で実装する。
/// </summary>
public sealed class WebSocketFrameSink(Func<ReadOnlyMemory<byte>, Task> send) : IFrameSink
{
    private FrameBuffer[] _planes = [];

    public FrameTransport Kind => FrameTransport.WebSocket;

    public bool TryAcquire(int width, int height, out FrameBuffer buffer)
    {
        lock (this)
        {
            if (_planes.Length == 0 || _planes[0].Width != width || _planes[0].Height != height)
                _planes = [new(width, height, 0), new(width, height, 1), new(width, height, 2)];
            foreach (var p in _planes)
            {
                if (p.TryAcquire()) { buffer = p; return true; }
            }
        }
        buffer = null!;
        return false;
    }

    public void Publish(FrameBuffer buffer, FrameMeta meta)
    {
        new FrameHeader(meta.Sequence, buffer.Width, buffer.Height, buffer.Plane, meta.RenderMs,
                FrameHeader.NowUnixMs()).Write(buffer.Data);
        _ = SendAndRelease(buffer);
    }

    private async Task SendAndRelease(FrameBuffer buffer)
    {
        try { await send(buffer.Data).ConfigureAwait(false); }
        finally { buffer.Release(); }
    }
}
