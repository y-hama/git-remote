using ILGPU;
using ILGPU.Algorithms;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>全方位の明るさの表。周りの光は、どの種類もこの表にして扱う。</summary>
/// <remarks>
/// 正距円筒図法で、行は天頂（+Z）から真下へ、列は +X から +Y へ回る。値は、上を向いた面の照度が 1（照明の強さ 1）になるようにそろえる。
/// <see cref="Data"/> は、画素の赤緑青、行を選ぶ確率の累積、行の中で列を選ぶ確率の累積、面の向きごとの照らされる量の順に並ぶ。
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
        var data = new float[count * 3 + height + count + Across * Down * 3];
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
        Spread(pixels, width, height, scale).CopyTo(data, count * 3 + height + count);
        return new(width, height, data, light.Max() <= 8 * mean);
    }

    /// <summary>面の向きごとの、何にも遮られない時に照らされる光の量の表の大きさ。並びは、色の表と同じ。</summary>
    private const int Across = 64, Down = 32;

    /// <summary>面の向きごとに、面の側の全ての向きの光を、傾きの余弦を掛けて積分し、π で割った値（<see cref="Unshadowed"/>）。</summary>
    private static float[] Spread(Vector3D[] pixels, int width, int height, double scale)
    {
        // 余弦の重みは向きに対してなめらかなので、光の表は、立体角で重み付けして小さくまとめてから積分する。
        // 粗い表は、光線が読むのと同じ混ぜ方（周りの4画素）で細かく分けてから使う。
        if (width < 2 * Across || height < 2 * Down)
            (pixels, width, height) = Finer(pixels, width, height);
        var (w, h) = (Math.Min(width, 2 * Across), Math.Min(height, 2 * Down));
        var parts = new (double X, double Y, double Z, Vector3D Power)[w * h];
        for (var y = 0; y < height; y++)
        {
            var (theta, row) = (Math.PI * (y + 0.5) / height, y * h / height);
            var solid = (Math.Cos(Math.PI * y / height) - Math.Cos(Math.PI * (y + 1) / height)) * (2 * Math.PI / width);
            for (var x = 0; x < width; x++)
            {
                var (phi, i) = (2 * Math.PI * (x + 0.5) / width, row * w + x * w / width);
                var power = pixels[y * width + x] * (solid * scale / Math.PI);
                var bright = power.X + power.Y + power.Z + 1e-30;
                var (px, py, pz, sum) = parts[i];
                parts[i] = (px + bright * Math.Sin(theta) * Math.Cos(phi), py + bright * Math.Sin(theta) * Math.Sin(phi), pz + bright * Math.Cos(theta), sum + power);
            }
        }
        // まとめた光の向きは、明るさで重み付けした向きの平均。
        for (var i = 0; i < parts.Length; i++)
        {
            var (x, y, z, power) = parts[i];
            var length = Math.Sqrt(x * x + y * y + z * z);
            parts[i] = length > 0 ? (x / length, y / length, z / length, power) : (0, 0, 1, Vector3D.Zero);
        }
        var table = new float[Across * Down * 3];
        Parallel.For(0, Down, row =>
        {
            // 行は天頂と真下を含む。間の向きは、周りの4つを混ぜて読む。
            var theta = Math.PI * row / (Down - 1);
            for (var column = 0; column < Across; column++)
            {
                var phi = 2 * Math.PI * column / Across;
                var (nx, ny, nz) = (Math.Sin(theta) * Math.Cos(phi), Math.Sin(theta) * Math.Sin(phi), Math.Cos(theta));
                var sum = Vector3D.Zero;
                foreach (var (x, y, z, power) in parts)
                {
                    var facing = nx * x + ny * y + nz * z;
                    if (facing > 0)
                        sum += power * facing;
                }
                var i = 3 * (row * Across + column);
                (table[i], table[i + 1], table[i + 2]) = ((float)sum.X, (float)sum.Y, (float)sum.Z);
            }
        });
        return table;
    }

    private static (Vector3D[] Pixels, int Width, int Height) Finer(Vector3D[] pixels, int width, int height)
    {
        var (across, down) = (width * ((2 * Across + width - 1) / width), height * ((2 * Down + height - 1) / height));
        var finer = new Vector3D[across * down];
        for (var j = 0; j < down; j++)
        {
            var y = (j + 0.5) * height / down - 0.5;
            var top = (int)Math.Floor(y);
            var (upper, lower, b) = (Math.Clamp(top, 0, height - 1), Math.Clamp(top + 1, 0, height - 1), y - top);
            for (var i = 0; i < across; i++)
            {
                var x = (i + 0.5) * width / across - 0.5;
                var start = (int)Math.Floor(x);
                var (left, right, a) = ((start + width) % width, (start + 1) % width, x - start);
                finer[j * across + i] = (pixels[upper * width + left] * (1 - a) + pixels[upper * width + right] * a) * (1 - b)
                    + (pixels[lower * width + left] * (1 - a) + pixels[lower * width + right] * a) * b;
            }
        }
        return (finer, across, down);
    }

    /// <summary>法線 n の面が、何にも遮られない時に表の全ての向きから照らされる光の量。</summary>
    internal static Float3 Unshadowed(ArrayView<float> table, int first, int width, int height, Float3 n)
    {
        var u = XMath.Atan2(n.Y, n.X) * (0.5f / XMath.PI);
        var x = (u - XMath.Floor(u)) * Across;
        var y = XMath.Acos(XMath.Clamp(n.Z, -1f, 1f)) * (1f / XMath.PI) * (Down - 1);
        var (i, j) = ((int)x, (int)y);
        var (a, b) = (x - i, y - j);
        var (left, right) = (i % Across, (i + 1) % Across);
        var (top, bottom) = (XMath.Clamp(j, 0, Down - 1), XMath.Clamp(j + 1, 0, Down - 1));
        var start = first + width * height * 3 + height + width * height;
        return (Texel(table, start, top * Across + left) * (1f - a) + Texel(table, start, top * Across + right) * a) * (1f - b)
            + (Texel(table, start, bottom * Across + left) * (1f - a) + Texel(table, start, bottom * Across + right) * a) * b;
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
