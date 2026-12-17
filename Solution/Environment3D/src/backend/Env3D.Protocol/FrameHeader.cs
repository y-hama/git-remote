using System.Buffers.Binary;

namespace Env3D.Protocol;

/// <summary>
/// フレームのヘッダ (64 バイト、リトルエンディアン)。共有メモリと WebSocket のどちらの転送路でも同じ形式 (設計 01 §9.3)。
/// 画素は RGBA8 で、ヘッダの直後に続く。
/// </summary>
/// <param name="PublishUnixMs">送り出した時刻 (Unix 時刻のミリ秒)。画面側で表示までの遅延を測る (NFR-07 B6)。</param>
public readonly record struct FrameHeader(long Sequence, int Width, int Height, int Plane, float RenderMs, double PublishUnixMs = 0)
{
    public const int Size = 64;
    public const uint Magic = 0x33444E45; // "END3" (Env3D)
    public const int Version = 1;

    public int PixelBytes => checked(Width * Height * 4);

    /// <summary>現在の Unix 時刻 (ミリ秒、小数あり)。</summary>
    public static double NowUnixMs() => (DateTime.UtcNow - DateTime.UnixEpoch).TotalMilliseconds;

    public void Write(Span<byte> dst)
    {
        if (dst.Length < Size) throw new ArgumentException("ヘッダには 64 バイト必要です", nameof(dst));
        dst[..Size].Clear();
        BinaryPrimitives.WriteUInt32LittleEndian(dst, Magic);
        BinaryPrimitives.WriteInt32LittleEndian(dst[4..], Version);
        BinaryPrimitives.WriteInt64LittleEndian(dst[8..], Sequence);
        BinaryPrimitives.WriteInt32LittleEndian(dst[16..], Width);
        BinaryPrimitives.WriteInt32LittleEndian(dst[20..], Height);
        BinaryPrimitives.WriteInt32LittleEndian(dst[24..], Plane);
        BinaryPrimitives.WriteSingleLittleEndian(dst[28..], RenderMs);
        BinaryPrimitives.WriteDoubleLittleEndian(dst[32..], PublishUnixMs);
    }

    public static FrameHeader Read(ReadOnlySpan<byte> src)
    {
        if (src.Length < Size || BinaryPrimitives.ReadUInt32LittleEndian(src) != Magic)
            throw new FormatException("フレームヘッダではありません");
        int ver = BinaryPrimitives.ReadInt32LittleEndian(src[4..]);
        if (ver != Version) throw new FormatException($"未対応のヘッダ版 {ver}");
        return new FrameHeader(
            BinaryPrimitives.ReadInt64LittleEndian(src[8..]),
            BinaryPrimitives.ReadInt32LittleEndian(src[16..]),
            BinaryPrimitives.ReadInt32LittleEndian(src[20..]),
            BinaryPrimitives.ReadInt32LittleEndian(src[24..]),
            BinaryPrimitives.ReadSingleLittleEndian(src[28..]),
            BinaryPrimitives.ReadDoubleLittleEndian(src[32..]));
    }
}
