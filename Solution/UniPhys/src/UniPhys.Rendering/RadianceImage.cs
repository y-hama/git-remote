using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>Radiance の .hdr（RGBE）の全方位の画像を読む。</summary>
public static class RadianceImage
{
    /// <summary>表の幅の上限。大きな画像は、平均して縮める。光の量は変わらない。</summary>
    private const int MostWide = 1024;

    public static EnvironmentMap? Load(string path, bool neutral = false)
    {
        try
        {
            using var stream = new BufferedStream(File.OpenRead(path));
            var (width, height, pixels) = Read(stream);
            var step = Math.Max(1, (width + MostWide - 1) / MostWide);
            var (w, h) = (width / step, height / step);
            var small = new Vector3D[w * h];
            for (var y = 0; y < h * step; y++)
                for (var x = 0; x < w * step; x++)
                    small[y / step * w + x / step] += pixels[y * width + x] * (1.0 / (step * step));
            return w > 0 && h > 0 ? EnvironmentMap.Create(w, h, small, neutral) : null;
        }
        catch (Exception e) when (e is IOException or InvalidDataException or UnauthorizedAccessException or FormatException or OverflowException)
        {
            return null;
        }
    }

    private static (int Width, int Height, Vector3D[] Pixels) Read(Stream stream)
    {
        string Line()
        {
            var text = new System.Text.StringBuilder();
            for (int c; (c = stream.ReadByte()) != '\n';)
                text.Append(c < 0 || text.Length > 1000 ? throw new InvalidDataException() : (char)c);
            return text.ToString();
        }
        if (!Line().StartsWith("#?", StringComparison.Ordinal))
            throw new InvalidDataException();
        while (Line().Length > 0) { }
        var size = Line().Split(' ', StringSplitOptions.RemoveEmptyEntries);
        if (size is not ["-Y", _, "+X", _])
            throw new InvalidDataException();
        var (height, width) = (int.Parse(size[1], System.Globalization.CultureInfo.InvariantCulture), int.Parse(size[3], System.Globalization.CultureInfo.InvariantCulture));
        if (width is < 1 or > 16384 || height is < 1 or > 8192)
            throw new InvalidDataException();
        var pixels = new Vector3D[width * height];
        var row = new byte[width * 4];
        byte Next() => stream.ReadByte() is var b and >= 0 ? (byte)b : throw new InvalidDataException();
        for (var y = 0; y < height; y++)
        {
            stream.ReadExactly(row, 0, 4);
            if (width is >= 8 and < 32768 && row[0] == 2 && row[1] == 2 && (row[2] << 8 | row[3]) == width)
            {
                // 行ごとの連長圧縮。成分ごとに並ぶ。
                for (var channel = 0; channel < 4; channel++)
                    for (var x = 0; x < width;)
                    {
                        int count = Next();
                        var run = count > 128;
                        count = run ? count - 128 : count;
                        if (count == 0 || x + count > width)
                            throw new InvalidDataException();
                        var value = run ? Next() : (byte)0;
                        for (var k = 0; k < count; k++, x++)
                            row[x * 4 + channel] = run ? value : Next();
                    }
            }
            else
                stream.ReadExactly(row, 4, row.Length - 4);
            for (var x = 0; x < width; x++)
                if (row[x * 4 + 3] is var exponent and > 0)
                    pixels[y * width + x] = new Vector3D(row[x * 4], row[x * 4 + 1], row[x * 4 + 2]) * Math.ScaleB(1, exponent - 136);
        }
        return (width, height, pixels);
    }
}
