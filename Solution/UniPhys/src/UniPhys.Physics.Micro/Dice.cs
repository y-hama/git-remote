using ILGPU.Algorithms;

namespace UniPhys.Physics.Micro;

/// <summary>番号から作る乱数。計算する順番によらず同じ値になるので、並列に解いても結果が変わらない。</summary>
internal static class Dice
{
    /// <summary>32ビットの値をかき混ぜる（MurmurHash3 の仕上げの計算）。</summary>
    public static uint Mix(uint v)
    {
        v ^= v >> 16;
        v *= 0x85EBCA6Bu;
        v ^= v >> 13;
        v *= 0xC2B2AE35u;
        return v ^ (v >> 16);
    }

    /// <summary>平均 0、標準偏差 1 の正規分布の、互いに関係の無い2つの値。</summary>
    public static (float, float) Normal(uint seed, uint turn, uint index)
    {
        var first = Mix(Mix(Mix(seed) + turn) + index);
        var second = Mix(first + 0x9E3779B9u);
        var radius = XMath.Sqrt(-2 * XMath.Log((first + 1f) * (1f / 4294967808f)));
        var angle = second * (2 * XMath.PI / 4294967296f);
        return (radius * XMath.Cos(angle), radius * XMath.Sin(angle));
    }
}
