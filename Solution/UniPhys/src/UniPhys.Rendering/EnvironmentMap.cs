using ILGPU;
using ILGPU.Algorithms;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>全方位の明るさの表。周りの光は、どの種類もこの表にして扱う。</summary>
/// <remarks>
/// 正距円筒図法で、行は天頂（+Z）から真下へ、列は +X から +Y へ回る。値は、上を向いた面の照度が 1（照明の強さ 1）になるようにそろえる。
/// <see cref="Data"/> は、画素の赤緑青、行を選ぶ確率の累積、行の中で列を選ぶ確率の累積の順に並ぶ。
/// </remarks>
public sealed class EnvironmentMap
{
    private EnvironmentMap(int width, int height, float[] data, bool uniform) => (Width, Height, Data, Uniform) = (width, height, data, uniform);

    public int Width { get; }
    public int Height { get; }
    public float[] Data { get; }
    /// <summary>明るい向きが偏っていないか。偏っていなければ、面の傾きに比例して向きを選ぶだけで、ざらつきが小さい。</summary>
    public bool Uniform { get; }

    /// <param name="radiance">天頂角と方位角ごとの色。単位は任意。</param>
    public static EnvironmentMap Create(int width, int height, Func<Vector3D, Vector3D> radiance)
    {
        var pixels = new Vector3D[width * height];
        for (var y = 0; y < height; y++)
            for (var x = 0; x < width; x++)
            {
                var (theta, phi) = (Math.PI * (y + 0.5) / height, 2 * Math.PI * (x + 0.5) / width);
                pixels[y * width + x] = radiance(new(Math.Sin(theta) * Math.Cos(phi), Math.Sin(theta) * Math.Sin(phi), Math.Cos(theta)));
            }
        return Create(width, height, pixels);
    }

    /// <param name="neutral">上を向いた面を照らす色が白になるように、色ごとの強さをそろえる（カメラの白の点合わせ）。</param>
    public static EnvironmentMap Create(int width, int height, Vector3D[] pixels, bool neutral = false)
    {
        static double Luminance(Vector3D c) => 0.2126 * c.X + 0.7152 * c.Y + 0.0722 * c.Z;
        var (up, color) = (0.0, Vector3D.Zero);
        for (var y = 0; y < height; y++)
        {
            // 行の帯を上から下まで積分した、余弦と立体角の積。
            var (top, bottom) = (Math.Min(Math.PI * y / height, Math.PI / 2), Math.Min(Math.PI * (y + 1) / height, Math.PI / 2));
            var weight = (Math.Pow(Math.Sin(bottom), 2) - Math.Pow(Math.Sin(top), 2)) / 2 * (2 * Math.PI / width);
            for (var x = 0; x < width; x++)
            {
                up += Luminance(pixels[y * width + x]) * weight;
                color += pixels[y * width + x] * weight;
            }
        }
        if (neutral && color.X > 0 && color.Y > 0 && color.Z > 0)
        {
            var gain = new Vector3D(up / color.X, up / color.Y, up / color.Z);
            pixels = [.. pixels.Select(p => new Vector3D(p.X * gain.X, p.Y * gain.Y, p.Z * gain.Z))];
        }
        // 上からの光が無い表は、そのまま使う。
        var scale = up > 0 ? Math.PI / up : 1;
        var count = width * height;
        var data = new float[count * 3 + height + count];
        for (var i = 0; i < count; i++)
            (data[3 * i], data[3 * i + 1], data[3 * i + 2]) = ((float)(pixels[i].X * scale), (float)(pixels[i].Y * scale), (float)(pixels[i].Z * scale));
        var light = pixels.Select(p => Luminance(p) * scale).ToArray();
        var mean = light.Average();
        var rows = new double[height];
        var weights = new double[width];
        var total = 0.0;
        for (var y = 0; y < height; y++)
        {
            var sine = Math.Sin(Math.PI * (y + 0.5) / height);
            var row = 0.0;
            for (var x = 0; x < width; x++)
            {
                // 表は周りの画素と混ぜて読むので、隣が明るい画素も選べるようにする。
                var bright = 0.0;
                for (var j = Math.Max(0, y - 1); j <= Math.Min(height - 1, y + 1); j++)
                    for (var k = -1; k <= 1; k++)
                        bright = Math.Max(bright, light[j * width + (x + k + width) % width]);
                weights[x] = 0.75 * light[y * width + x] + 0.25 * bright + 1e-3 * mean + 1e-12;
                row += weights[x];
            }
            var sum = 0.0;
            for (var x = 0; x < width; x++)
                data[count * 3 + height + y * width + x] = x == width - 1 ? 1f : (float)((sum += weights[x]) / row);
            total += rows[y] = row * sine;
        }
        var passed = 0.0;
        for (var y = 0; y < height; y++)
            data[count * 3 + y] = y == height - 1 ? 1f : (float)((passed += rows[y]) / total);
        return new(width, height, data, light.Max() <= 8 * mean);
    }

    /// <summary>d の向きの色。周りの4画素を混ぜる。</summary>
    internal static Float3 Look(ArrayView<float> table, int first, int width, int height, Float3 d)
    {
        var u = XMath.Atan2(d.Y, d.X) * (0.5f / XMath.PI);
        var x = (u - XMath.Floor(u)) * width - 0.5f;
        var y = XMath.Acos(XMath.Clamp(d.Z, -1f, 1f)) * (1f / XMath.PI) * height - 0.5f;
        var (i, j) = ((int)XMath.Floor(x), (int)XMath.Floor(y));
        var (a, b) = (x - i, y - j);
        var (left, right) = ((i + width) % width, (i + 1 + width) % width);
        var (top, bottom) = (XMath.Clamp(j, 0, height - 1), XMath.Clamp(j + 1, 0, height - 1));
        return (Texel(table, first, top * width + left) * (1f - a) + Texel(table, first, top * width + right) * a) * (1f - b)
            + (Texel(table, first, bottom * width + left) * (1f - a) + Texel(table, first, bottom * width + right) * a) * b;
    }

    private static Float3 Texel(ArrayView<float> table, int first, int i) => new(table[first + 3 * i], table[first + 3 * i + 1], table[first + 3 * i + 2]);

    /// <summary>[0, 1) の一様な u, v から、明るい向きほど多く向きを選ぶ。</summary>
    internal static Float3 Choose(ArrayView<float> table, int first, int width, int height, float u, float v)
    {
        var rows = first + width * height * 3;
        var y = Find(table, rows, height, v);
        var above = y > 0 ? table[rows + y - 1] : 0f;
        var within = (v - above) / XMath.Max(table[rows + y] - above, 1e-12f);
        var columns = rows + height + y * width;
        var x = Find(table, columns, width, u);
        var before = x > 0 ? table[columns + x - 1] : 0f;
        var along = (u - before) / XMath.Max(table[columns + x] - before, 1e-12f);
        var theta = XMath.PI * (y + XMath.Clamp(within, 0f, 1f)) / height;
        var phi = 2f * XMath.PI * (x + XMath.Clamp(along, 0f, 1f)) / width;
        return new(XMath.Sin(theta) * XMath.Cos(phi), XMath.Sin(theta) * XMath.Sin(phi), XMath.Cos(theta));
    }

    /// <summary><see cref="Choose"/> が d の向きを選ぶ確率の密度（立体角あたり）。</summary>
    internal static float Chance(ArrayView<float> table, int first, int width, int height, Float3 d)
    {
        var u = XMath.Atan2(d.Y, d.X) * (0.5f / XMath.PI);
        var x = XMath.Clamp((int)((u - XMath.Floor(u)) * width), 0, width - 1);
        var theta = XMath.Acos(XMath.Clamp(d.Z, -1f, 1f));
        var y = XMath.Clamp((int)(theta * (1f / XMath.PI) * height), 0, height - 1);
        var rows = first + width * height * 3;
        var columns = rows + height + y * width;
        var row = table[rows + y] - (y > 0 ? table[rows + y - 1] : 0f);
        var column = table[columns + x] - (x > 0 ? table[columns + x - 1] : 0f);
        return row * column * width * height / (2f * XMath.PI * XMath.PI * XMath.Max(XMath.Sin(theta), 1e-4f));
    }

    /// <summary>first から並ぶ count 個の累積の中で、value を超える最初の番号。</summary>
    private static int Find(ArrayView<float> table, int first, int count, float value)
    {
        var (low, high) = (0, count - 1);
        while (low < high)
        {
            var middle = (low + high) / 2;
            if (table[first + middle] > value)
                high = middle;
            else
                low = middle + 1;
        }
        return low;
    }
}
