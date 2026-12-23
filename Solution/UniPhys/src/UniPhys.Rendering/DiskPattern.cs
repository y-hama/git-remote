using ILGPU.Algorithms;

namespace UniPhys.Rendering;

/// <summary>円盤から来る光と、奥の光が通り抜ける割合。</summary>
/// <remarks>枚数は、ILGPU 1.5.3 がこの型とほかの型を取り違えないように、並びを変える役目も持つ（<see cref="KerrRay"/> と同じ）。</remarks>
public readonly struct DiskLight(Float3 light, float left, int sheets = 1)
{
    public readonly Float3 Light = light;
    public readonly float Left = left;
    /// <summary>重なっている円盤の数。</summary>
    public readonly int Sheets = sheets;

    /// <summary>この奥に、もう1枚ある時の合計。</summary>
    public DiskLight Through(DiskLight behind) => new(Light + behind.Light * Left, Left * behind.Left, Sheets + behind.Sheets);
}

/// <summary>
/// 円盤のガスの、乱れによる濃淡。乱数で作ったむらを、半径ごとに違う速さで回して引き伸ばす。
/// むらは、磁場による乱れと同じように、数回まわる間に消えて、新しいものに入れ替わる。
/// </summary>
public static class DiskPattern
{
    /// <summary>むらが生まれてから消えるまでの時間 [GM/c³] と、同じむらに戻るまでの数。</summary>
    public const int Life = 90, Seeds = 64;

    /// <summary>濃さ（0〜1）。</summary>
    /// <param name="depth">内側の縁からの、半径の対数の差。</param>
    /// <param name="angle">遠くの人が見る角度。</param>
    /// <param name="rate">ガスの角速度。</param>
    /// <param name="width">1画素が覆う depth の幅。これより細かい模様は、平均にする。</param>
    public static float At(float depth, float angle, float rate, float time, float width)
    {
        var sum = 0f;
        for (var layer = 0; layer < 2; layer++)
        {
            // 2組のむらを半周期ずらして重ね、消える時と生まれる時の重みを 0 にする。
            var phase = time / Life + layer * 0.5f + Seeds;
            var turn = XMath.Floor(phase);
            var age = phase - turn;
            var weight = 1f - XMath.Abs(2f * age - 1f);
            // 生まれた時から、少し引き伸ばされているとする。
            var spun = rate * (age + 0.35f) * Life;
            sum += weight * Cloud(depth, (angle - spun) / (2f * XMath.PI), 1.5f * spun / (2f * XMath.PI), width, ((int)turn % Seeds) * 2 + layer);
        }
        var stretched = XMath.Clamp((sum - 0.34f) / 0.32f, 0f, 1f);
        return stretched * stretched * (3f - 2f * stretched);
    }

    private static float Cloud(float depth, float around, float shear, float width, int seed)
    {
        var (sum, size, total) = (0f, 1f, 0f);
        var (rings, spokes) = (8f, 3);
        for (var octave = 0; octave < 6; octave++)
        {
            // 引き伸ばされた模様は、半径の向きに細かくなる。
            var fine = XMath.Clamp(1.6f - (rings + spokes * shear) * width * 1.6f, 0f, 1f);
            sum += size * (0.5f + fine * (Lattice(depth * rings, around * spokes, spokes, seed * 8 + octave) - 0.5f));
            total += size;
            size *= 0.78f;
            rings *= 2.1f;
            spokes *= 2;
        }
        return sum / total;
    }

    /// <summary>格子の点に置いた乱数を、滑らかにつないだもの。y は period ごとに同じ値に戻る。</summary>
    private static float Lattice(float x, float y, int period, int seed)
    {
        var (fx, fy) = (XMath.Floor(x), XMath.Floor(y));
        var (i, j) = ((int)fx, (int)fy);
        var (u, v) = (x - fx, y - fy);
        (u, v) = (u * u * (3f - 2f * u), v * v * (3f - 2f * v));
        var (j0, j1) = (((j % period) + period) % period, (((j + 1) % period) + period) % period);
        return (Dice(i, j0, seed) * (1f - u) + Dice(i + 1, j0, seed) * u) * (1f - v) + (Dice(i, j1, seed) * (1f - u) + Dice(i + 1, j1, seed) * u) * v;
    }

    /// <summary>整数の組から決まる、0〜1 の乱数。</summary>
    internal static float Dice(int x, int y, int z)
    {
        var h = (uint)x * 0x8da6b343u ^ (uint)y * 0xd8163841u ^ (uint)z * 0xcb1ab31fu;
        h = (h ^ h >> 15) * 0x2c1b3c6du;
        h = (h ^ h >> 12) * 0x297a2d39u;
        return (h ^ h >> 15) * (1f / 4294967296f);
    }
}
