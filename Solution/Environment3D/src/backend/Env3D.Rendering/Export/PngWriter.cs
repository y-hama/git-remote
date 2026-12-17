using System.Buffers.Binary;
using System.IO.Compression;

namespace Env3D.Rendering.Export;

/// <summary>PNG の書き出し (RGB 8bit / 16bit、フィルタなし、zlib 圧縮)。16bit に対応するため自前で持つ。</summary>
public static class PngWriter
{
    private static readonly uint[] CrcTable = MakeCrcTable();

    private static uint[] MakeCrcTable()
    {
        var t = new uint[256];
        for (uint n = 0; n < 256; n++)
        {
            uint c = n;
            for (int k = 0; k < 8; k++) c = (c & 1) != 0 ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            t[n] = c;
        }
        return t;
    }

    private static uint Crc(ReadOnlySpan<byte> type, ReadOnlySpan<byte> data)
    {
        uint c = 0xFFFFFFFFu;
        foreach (var b in type) c = CrcTable[(c ^ b) & 0xFF] ^ (c >> 8);
        foreach (var b in data) c = CrcTable[(c ^ b) & 0xFF] ^ (c >> 8);
        return c ^ 0xFFFFFFFFu;
    }

    private static void Chunk(Stream s, string type, ReadOnlySpan<byte> data)
    {
        Span<byte> len = stackalloc byte[4];
        BinaryPrimitives.WriteUInt32BigEndian(len, (uint)data.Length);
        s.Write(len);
        var t = System.Text.Encoding.ASCII.GetBytes(type);
        s.Write(t);
        s.Write(data);
        BinaryPrimitives.WriteUInt32BigEndian(len, Crc(t, data));
        s.Write(len);
    }

    /// <summary>rgb は 0〜1 (sRGB に変換済み) の値を画素ごとに 3 個、上の行から。bits は 8 か 16。</summary>
    public static void Write(Stream s, int width, int height, ReadOnlySpan<float> rgb, int bits)
    {
        if (bits is not (8 or 16)) throw new ArgumentOutOfRangeException(nameof(bits));
        if (rgb.Length < width * height * 3) throw new ArgumentException("画素が足りません");
        s.Write([0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A]);
        var ihdr = new byte[13];
        BinaryPrimitives.WriteUInt32BigEndian(ihdr, (uint)width);
        BinaryPrimitives.WriteUInt32BigEndian(ihdr.AsSpan(4), (uint)height);
        ihdr[8] = (byte)bits; ihdr[9] = 2;   // RGB
        Chunk(s, "IHDR", ihdr);
        using var ms = new MemoryStream();
        using (var z = new ZLibStream(ms, CompressionLevel.Optimal, leaveOpen: true))
        {
            int bpp = bits / 8 * 3;
            var row = new byte[1 + width * bpp];
            for (int y = 0; y < height; y++)
            {
                row[0] = 0;
                for (int x = 0; x < width; x++)
                    for (int c = 0; c < 3; c++)
                    {
                        float v = Math.Clamp(rgb[(y * width + x) * 3 + c], 0f, 1f);
                        if (bits == 8) row[1 + x * 3 + c] = (byte)(v * 255f + 0.5f);
                        else BinaryPrimitives.WriteUInt16BigEndian(row.AsSpan(1 + (x * 3 + c) * 2), (ushort)(v * 65535f + 0.5f));
                    }
                z.Write(row);
            }
        }
        Chunk(s, "IDAT", ms.ToArray());
        Chunk(s, "IEND", []);
    }
}
