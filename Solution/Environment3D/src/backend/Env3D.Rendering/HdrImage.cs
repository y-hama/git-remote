namespace Env3D.Rendering;

/// <summary>Radiance HDR (.hdr, RGBE) の読み込み。平坦な形式と新しい RLE に対応。</summary>
public static class HdrImage
{
    public static (int Width, int Height, float[] Rgb) Load(string path)
    {
        using var s = File.OpenRead(path);
        return Load(s);
    }

    public static (int Width, int Height, float[] Rgb) Load(Stream s)
    {
        string ReadLine()
        {
            var sb = new System.Text.StringBuilder();
            int c;
            while ((c = s.ReadByte()) >= 0 && c != '\n') sb.Append((char)c);
            if (c < 0 && sb.Length == 0) throw new InvalidDataException("HDR のヘッダが途中で終わっています");
            return sb.ToString();
        }
        string first = ReadLine();
        if (!first.StartsWith("#?")) throw new InvalidDataException("Radiance HDR ではありません");
        while (true)
        {
            string line = ReadLine();
            if (line.Length == 0) break;
            if (line.StartsWith("FORMAT=") && line != "FORMAT=32-bit_rle_rgbe") throw new InvalidDataException($"未対応の形式: {line}");
        }
        var res = ReadLine().Split(' ', StringSplitOptions.RemoveEmptyEntries);
        if (res.Length != 4 || res[0] != "-Y" || res[2] != "+X") throw new InvalidDataException("未対応の画像の向き (-Y H +X W のみ)");
        int h = int.Parse(res[1]), w = int.Parse(res[3]);
        if (w <= 0 || h <= 0 || (long)w * h > 64L * 1024 * 1024) throw new InvalidDataException("画像の大きさが正しくありません");
        var rgb = new float[w * h * 3];
        var scan = new byte[w * 4];
        for (int y = 0; y < h; y++)
        {
            ReadScanline(s, scan, w);
            for (int x = 0; x < w; x++)
            {
                int e = scan[x * 4 + 3];
                float f = e == 0 ? 0 : MathF.ScaleB(1f, e - 136);
                rgb[(y * w + x) * 3] = scan[x * 4] * f;
                rgb[(y * w + x) * 3 + 1] = scan[x * 4 + 1] * f;
                rgb[(y * w + x) * 3 + 2] = scan[x * 4 + 2] * f;
            }
        }
        return (w, h, rgb);
    }

    private static int Byte(Stream s) => s.ReadByte() is int b and >= 0 ? b : throw new InvalidDataException("HDR の画素が途中で終わっています");

    private static void ReadScanline(Stream s, byte[] scan, int w)
    {
        int a = Byte(s), b = Byte(s), c = Byte(s), d = Byte(s);
        if (w < 8 || w > 0x7fff || a != 2 || b != 2 || (c & 0x80) != 0)
        {
            // 平坦な形式
            scan[0] = (byte)a; scan[1] = (byte)b; scan[2] = (byte)c; scan[3] = (byte)d;
            for (int i = 4; i < w * 4; i++) scan[i] = (byte)Byte(s);
            return;
        }
        if ((c << 8 | d) != w) throw new InvalidDataException("HDR の走査線の幅が違います");
        for (int ch = 0; ch < 4; ch++)
        {
            int x = 0;
            while (x < w)
            {
                int n = Byte(s);
                if (n > 128)
                {
                    n -= 128;
                    if (x + n > w) throw new InvalidDataException("HDR の圧縮が壊れています");
                    byte v = (byte)Byte(s);
                    for (int k = 0; k < n; k++) scan[(x++) * 4 + ch] = v;
                }
                else
                {
                    if (n == 0 || x + n > w) throw new InvalidDataException("HDR の圧縮が壊れています");
                    for (int k = 0; k < n; k++) scan[(x++) * 4 + ch] = (byte)Byte(s);
                }
            }
        }
    }
}
