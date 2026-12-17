using Env3D.Protocol;

namespace Env3D.Rendering;

/// <summary>1 フレーム分の画素バッファ (ヘッダ 64 バイト + RGBA8)。設計 01 §9.3。</summary>
public sealed class FrameBuffer(int width, int height, int plane)
{
    private int _inUse;
    public int Width { get; } = width;
    public int Height { get; } = height;
    public int Plane { get; } = plane;
    public byte[] Data { get; } = new byte[FrameHeader.Size + width * height * 4];
    public Span<byte> Pixels => Data.AsSpan(FrameHeader.Size);

    /// <summary>空いていれば使用中にする。</summary>
    public bool TryAcquire() => Interlocked.CompareExchange(ref _inUse, 1, 0) == 0;
    public void Release() => Volatile.Write(ref _inUse, 0);
}

public sealed record FrameMeta(long Sequence, float RenderMs, long Step = -1);

/// <summary>フレームの転送路 (設計 01 §9.3)。</summary>
public interface IFrameSink
{
    FrameTransport Kind { get; }
    /// <summary>空きバッファを得る。無ければ false (このフレームは捨てる)。</summary>
    bool TryAcquire(int width, int height, out FrameBuffer buffer);
    /// <summary>送る。送り終えたら実装側が buffer を解放する。</summary>
    void Publish(FrameBuffer buffer, FrameMeta meta);
}
