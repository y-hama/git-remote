using ILGPU;
using ILGPU.Algorithms;

namespace UniPhys.Rendering;

/// <summary>無限に遠い星空。星の並びは乱数で決め、いつも同じになる。</summary>
public static class Starlight
{
    /// <summary>向き d（長さ1）から来る光。</summary>
    /// <param name="shift">振動数の倍率。</param>
    public static Float3 Seen(Float3 d, float pixel, float shift, int first, ArrayView<float> table)
    {
        var (x, y, z) = (XMath.Abs(d.X), XMath.Abs(d.Y), XMath.Abs(d.Z));
        // 立方体の6つの面を、同じ数の格子に切る。
        var (face, u, v, w) = x >= y && x >= z ? (d.X > 0f ? 0 : 1, d.Y, d.Z, x) : y >= z ? (d.Y > 0f ? 2 : 3, d.X, d.Z, y) : (d.Z > 0f ? 4 : 5, d.X, d.Y, z);
        (u, v) = (u / w, v / w);
        // 天の川。銀河の面からの角度で明るさが決まり、塵の雲がまだらに隠す。
        var height = 0.35f * d.X + 0.62f * d.Y - 0.70f * d.Z;
        var cloud = Cloud(d * 5f);
        var band = XMath.Exp(-height * height * 14f);
        var dust = XMath.Exp(-height * height * 160f) * XMath.Clamp(3f * Cloud(d * 9f + new Float3(7f, 3f, 5f)) - 1f, 0f, 1f);
        var sum = new Float3(0.55f, 0.6f, 0.75f) * (0.022f * band * (0.2f + 1.5f * cloud * cloud) * (1f - 0.8f * dust));
        // 星は点なので、届く光の量は決まっている。画素が細かいほど、その光が狭い所に集まって明るい。
        var finest = XMath.Max(pixel, 4e-4f);
        var gathered = 1.2e-6f / (finest * finest);
        for (var layer = 0; layer < 3; layer++)
        {
            var cells = layer == 0 ? 24f : layer == 1 ? 80f : 230f;
            var (a, b) = ((u + 1f) * 0.5f * cells, (v + 1f) * 0.5f * cells);
            var (i, j) = ((int)a, (int)b);
            var seed = face * 16 + layer * 4 + 1000;
            // 天の川の中ほど、暗い星が多い。
            if (DiskPattern.Dice(i, j, seed) > (layer == 0 ? 0.12f : layer == 1 ? 0.1f + 0.15f * band : 0.1f + 0.4f * band))
                continue;
            var (sx, sy) = (i + 0.15f + 0.7f * DiskPattern.Dice(i, j, seed + 1), j + 0.15f + 0.7f * DiskPattern.Dice(i, j, seed + 2));
            // 格子の差を、角度に直す。
            var scale = 2f / cells * w;
            var away = ((a - sx) * (a - sx) + (b - sy) * (b - sy)) * scale * scale;
            var size = 0.6f * finest;
            var share = XMath.Exp(-away / (2f * size * size));
            if (share < 0.01f)
                continue;
            var luck = DiskPattern.Dice(i, j, seed + 3);
            // 明るい星ほど少ない。
            var bright = gathered * (layer == 0 ? 0.35f : layer == 1 ? 0.12f : 0.05f) / XMath.Max(luck, 0.06f);
            var heat = (0.5f + 1.4f * DiskPattern.Dice(j, i, seed + 3)) * shift;
            var tint = DopplerTable.Tinted(first, heat, heat, new(1f, 1f, 1f), table);
            sum += tint * (bright * share / XMath.Max(XMath.Max(tint.X, tint.Y), XMath.Max(tint.Z, 1e-20f)));
        }
        return sum;
    }

    private static float Cloud(Float3 p)
    {
        var (sum, size) = (0f, 0.5f);
        for (var octave = 0; octave < 5; octave++)
        {
            sum += size * Lattice(p, octave);
            p *= 2.1f;
            size *= 0.5f;
        }
        return sum;
    }

    private static float Lattice(Float3 p, int seed)
    {
        var (fx, fy, fz) = (XMath.Floor(p.X), XMath.Floor(p.Y), XMath.Floor(p.Z));
        var (u, v, w) = (p.X - fx, p.Y - fy, p.Z - fz);
        (u, v, w) = (u * u * (3f - 2f * u), v * v * (3f - 2f * v), w * w * (3f - 2f * w));
        var sum = 0f;
        for (var n = 0; n < 8; n++)
        {
            var (i, j, k) = (n & 1, n >> 1 & 1, n >> 2);
            sum += DiskPattern.Dice((int)fx + i, (int)fy + j, ((int)fz + k) * 31 + seed) * (i == 0 ? 1f - u : u) * (j == 0 ? 1f - v : v) * (k == 0 ? 1f - w : w);
        }
        return sum;
    }
}
