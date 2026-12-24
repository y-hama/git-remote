using ILGPU.Algorithms;

namespace UniPhys.Learning;

/// <summary>番号から決まる乱数。同じ番号からは、いつも同じ値が出るので、どの順に計算しても結果が変わらない。</summary>
public static class Randomness
{
    /// <summary>よく混ぜた 32 ビットの数（PCG の出力関数）。</summary>
    public static uint Mix(uint x)
    {
        x = x * 747796405u + 2891336453u;
        x = ((x >> (int)((x >> 28) + 4u)) ^ x) * 277803737u;
        return (x >> 22) ^ x;
    }

    public static uint Mix(uint a, uint b, uint c) => Mix(a + Mix(b + Mix(c)));

    /// <summary>0 以上 1 未満。</summary>
    public static float Uniform(uint bits) => (bits >> 8) * (1f / 16777216f);

    /// <summary>平均 0、標準偏差 1 の正規分布。</summary>
    public static float Normal(uint a, uint b, uint c)
    {
        var bits = Mix(a, b, c);
        return XMath.Sqrt(-2 * XMath.Log(1 - Uniform(bits))) * XMath.Cos(2 * XMath.PI * Uniform(Mix(bits + 1)));
    }

    /// <summary>0 以上 count 未満の番号の並べ替えの、i 番目。</summary>
    /// <param name="half">4^half が count 以上になる、最小の数。</param>
    public static int Shuffled(int i, int count, int half, uint seed)
    {
        var mask = (1u << half) - 1;
        var x = (uint)i;
        // 4^half 個の並べ替えを、範囲に入るまで繰り返す。元の範囲の番号どうしの並べ替えになる。
        do
        {
            uint left = x >> half, right = x & mask;
            for (var round = 0u; round < 4; round++)
            {
                var next = left ^ (Mix(right, seed, round) & mask);
                left = right;
                right = next;
            }
            x = (left << half) | right;
        }
        while (x >= (uint)count);
        return (int)x;
    }

    public static int HalfBits(int count)
    {
        var half = 1;
        while (1L << (2 * half) < count)
            half++;
        return half;
    }
}
