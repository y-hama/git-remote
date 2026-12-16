using Env3D.Protocol;

namespace Env3D.Server;

/// <summary>1 フレーム分の画素バッファ (ヘッダ 64 バイト + RGBA8)。</summary>
public sealed class FrameBuffer(int width, int height, int plane)
{
    public int Width { get; } = width;
    public int Height { get; } = height;
    public int Plane { get; } = plane;
    public byte[] Data { get; } = new byte[FrameHeader.Size + width * height * 4];
    public Span<byte> Pixels => Data.AsSpan(FrameHeader.Size);
    internal volatile bool InUse;
}

public sealed record FrameMeta(long Sequence, float RenderMs);

/// <summary>フレームの転送路 (設計 01 §9.3)。</summary>
public interface IFrameSink
{
    FrameTransport Kind { get; }
    /// <summary>空きバッファを得る。無ければ false (このフレームは捨てる)。</summary>
    bool TryAcquire(int width, int height, out FrameBuffer buffer);
    void Publish(FrameBuffer buffer, FrameMeta meta);
}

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
                if (!p.InUse) { p.InUse = true; buffer = p; return true; }
            }
        }
        buffer = null!;
        return false;
    }

    public void Publish(FrameBuffer buffer, FrameMeta meta)
    {
        new FrameHeader(meta.Sequence, buffer.Width, buffer.Height, buffer.Plane, meta.RenderMs).Write(buffer.Data);
        _ = SendAndRelease(buffer);
    }

    private async Task SendAndRelease(FrameBuffer buffer)
    {
        try { await send(buffer.Data).ConfigureAwait(false); }
        finally { buffer.InUse = false; }
    }
}
