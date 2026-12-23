using System.IO.Compression;
using ILGPU;
using ILGPU.Algorithms;

namespace UniPhys.Rendering;

/// <summary>無限に遠い星空。星の向き、明るさ、色は、ヒッパルコス衛星の星表の実際の値。天の川は、知られている星と塵の分布から計算したもの。</summary>
/// <remarks>値は Sky/sky.bin.gz に入れてある（作り方は docs の仕様18）。銀河の中心を X、銀河の北極を Z とする座標で持つ。</remarks>
public static class Starlight
{
    private const int wide = 1536, tall = 768, texture = wide * tall * 3;
    /// <summary>星を探すための、立方体の1つの面を切る格子の数。</summary>
    private const int cells = 48;
    private const int stars = texture + 6 * cells * cells + 1, stride = 5;
    /// <summary>星の像の半径の上限（向きの差）。格子の境目の近くの星は、これだけ余裕を見て隣の格子にも入れる。</summary>
    private const float widest = 0.012f;
    /// <summary>0等星から届く光の量と、天の川の最も明るい所。画面の明るさに合わせて選ぶ。</summary>
    private const float brightest = 4e-5f, band = 0.075f;

    private static readonly Lazy<float[]> table = new(Load);
    /// <summary>カーネルに渡す表。天の川の色、格子ごとの最初の星の番号、星（向き、光の量、色の温度）の順。</summary>
    public static float[] Table => table.Value;

    private static float[] Load()
    {
        using var stream = new BinaryReader(new GZipStream(typeof(Starlight).Assembly.GetManifestResourceStream("sky.bin.gz")!, CompressionMode.Decompress));
        var (count, width, height) = (stream.ReadInt32(), stream.ReadInt32(), stream.ReadInt32());
        if (width != wide || height != tall)
            throw new InvalidDataException("星空の表の大きさが違います。");
        var place = new float[3 * count];
        for (var i = 0; i < place.Length; i++)
            place[i] = stream.ReadInt16() / 32767f;
        var light = new float[count];
        for (var i = 0; i < count; i++)
            light[i] = brightest * MathF.Pow(10, -0.4f * (stream.ReadUInt16() / 1000f - 2));
        var heat = new float[count];
        for (var i = 0; i < count; i++)
        {
            // 色指数 B−V から温度を求める式（Ballesteros 2012）。
            var index = stream.ReadByte() / 80.0 - 0.5;
            heat[i] = (float)(4600 * (1 / (0.92 * index + 1.7) + 1 / (0.92 * index + 0.62)) / DopplerTable.White);
        }
        var found = new List<int>[6 * cells * cells];
        for (var i = 0; i < found.Length; i++)
            found[i] = [];
        for (var i = 0; i < count; i++)
        {
            var d = new Float3(place[3 * i], place[3 * i + 1], place[3 * i + 2]);
            for (var face = 0; face < 6; face++)
            {
                var (u, v, w) = On(face, d);
                if (w < 0.5f)
                    continue;
                var margin = 2 * widest;
                var (u0, u1, v0, v1) = (Cell(u / w - margin), Cell(u / w + margin), Cell(v / w - margin), Cell(v / w + margin));
                if (Math.Abs(u / w) > 1 + margin || Math.Abs(v / w) > 1 + margin)
                    continue;
                for (var y = v0; y <= v1; y++)
                    for (var x = u0; x <= u1; x++)
                        found[(face * cells + y) * cells + x].Add(i);
            }
        }
        var all = new float[stars + stride * found.Sum(f => f.Count)];
        for (var y = 0; y < tall; y++)
        {
            var row = stream.ReadBytes(3 * wide);
            for (var x = 0; x < row.Length; x++)
            {
                // 隣との差で入っている。
                if (x >= 3)
                    row[x] += row[x - 3];
                all[y * 3 * wide + x] = band * MathF.Pow(row[x] / 255f, 2);
            }
        }
        var next = 0;
        for (var i = 0; i < found.Length; i++)
        {
            all[texture + i] = next;
            foreach (var s in found[i])
            {
                var to = stars + stride * next++;
                (all[to], all[to + 1], all[to + 2], all[to + 3], all[to + 4]) = (place[3 * s], place[3 * s + 1], place[3 * s + 2], light[s], heat[s]);
            }
        }
        all[texture + found.Length] = next;
        return all;
    }

    /// <summary>立方体の面の上の位置と、面に垂直な成分。</summary>
    private static (float U, float V, float W) On(int face, Float3 d)
    {
        var sign = (face & 1) == 0 ? 1f : -1f;
        var axis = face >> 1;
        return axis == 0 ? (d.Y, d.Z, sign * d.X) : axis == 1 ? (d.X, d.Z, sign * d.Y) : (d.X, d.Y, sign * d.Z);
    }

    private static int Cell(float at) => XMath.Clamp((int)((at + 1f) * 0.5f * cells), 0, cells - 1);

    /// <summary>向き d（長さ1）から来る光。</summary>
    /// <param name="pixel">1画素の角度。</param>
    /// <param name="shift">振動数の倍率。</param>
    public static Float3 Seen(Float3 d, float pixel, float shift, int first, ArrayView<float> tints, ArrayView<float> sky)
    {
        // シーンの向きから、銀河の座標へ。天の川が、画面を斜めに横切るように選んだ。
        d = new(0.270349f * d.X + 0.914377f * d.Y + -0.301373f * d.Z, -0.806394f * d.X + 0.386070f * d.Y + 0.447972f * d.Z, 0.525966f * d.X + 0.121917f * d.Y + 0.841722f * d.Z);
        d = d.Normalized();
        var sum = Band(d, sky) * (shift * shift * shift);
        var (x, y, z) = (XMath.Abs(d.X), XMath.Abs(d.Y), XMath.Abs(d.Z));
        var face = x >= y && x >= z ? (d.X > 0f ? 0 : 1) : y >= z ? (d.Y > 0f ? 2 : 3) : d.Z > 0f ? 4 : 5;
        var (u, v, w) = On(face, d);
        var cell = texture + (face * cells + Cell(v / w)) * cells + Cell(u / w);
        // 星は点なので、届く光の量は決まっている。画素が細かいほど、その光が狭い所に集まって明るい。
        var size = XMath.Clamp(0.6f * pixel, 1e-4f, widest / 3f);
        var narrow = 1f / (2f * size * size);
        var end = (int)sky[cell + 1];
        for (var i = (int)sky[cell]; i < end; i++)
        {
            var at = stars + stride * i;
            var away = d - new Float3(sky[at], sky[at + 1], sky[at + 2]);
            var share = away.LengthSquared() * narrow;
            if (share < 5f)
            {
                var heat = sky[at + 4] * shift;
                var tint = DopplerTable.Tinted(first, heat, heat, new(1f, 1f, 1f), tints);
                sum += tint * (sky[at + 3] * narrow * XMath.Exp(-share) * shift * shift * shift / XMath.Max(XMath.Max(tint.X, tint.Y), XMath.Max(tint.Z, 1e-20f)));
            }
        }
        return sum;
    }

    /// <summary>星に分けて見えない、天の川の光。</summary>
    private static Float3 Band(Float3 d, ArrayView<float> sky)
    {
        var x = (XMath.Atan2(d.Y, d.X) / (2f * XMath.PI) + 0.5f) * wide - 0.5f + wide;
        var y = XMath.Clamp((0.5f - XMath.Asin(XMath.Clamp(d.Z, -1f, 1f)) / XMath.PI) * tall - 0.5f, 0f, tall - 1.001f);
        var (i, j) = ((int)x, (int)y);
        var (u, v) = (x - i, y - j);
        return (Texel(i, j, sky) * (1f - u) + Texel(i + 1, j, sky) * u) * (1f - v) + (Texel(i, j + 1, sky) * (1f - u) + Texel(i + 1, j + 1, sky) * u) * v;
    }

    private static Float3 Texel(int x, int y, ArrayView<float> sky)
    {
        var at = (y * wide + x % wide) * 3;
        return new(sky[at], sky[at + 1], sky[at + 2]);
    }
}
