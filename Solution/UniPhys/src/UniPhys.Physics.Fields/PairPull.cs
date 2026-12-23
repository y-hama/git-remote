using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;

namespace UniPhys.Physics.Fields;

/// <summary>すべての組の引力の和を、CPU でいくつもの組を一度に計算する命令を使って求める。</summary>
internal static class PairPull
{
    private const int block = 64;

    /// <summary>命令の幅の倍数に切り上げた、点の数。</summary>
    public static int Padded(int count) => (count + Vector512<float>.Count - 1) / Vector512<float>.Count * Vector512<float>.Count;

    /// <param name="lanes">Padded(count) 個ずつの、位置の3成分と、重力定数 × 質量。余った所の質量は 0。</param>
    /// <param name="softening2">力を丸める長さの2乗。</param>
    /// <param name="forces">点ごとの加速度と、ポテンシャルの大きさ。</param>
    public static void Sum(float[] lanes, int count, float softening2, StarPoint[] forces)
    {
        var n = Padded(count);
        Parallel.For(0, (count + block - 1) / block, at =>
        {
            var parts = MemoryMarshal.Cast<float, Vector512<float>>(lanes.AsSpan(0, 4 * n));
            var m = parts.Length / 4;
            var px = parts[..m];
            var py = parts.Slice(m, m);
            var pz = parts.Slice(2 * m, m);
            var pw = parts.Slice(3 * m, m);
            var (soft, half, three) = (Vector512.Create(softening2), Vector512.Create(0.5f), Vector512.Create(3f));
            for (var i = at * block; i < Math.Min((at + 1) * block, count); i++)
            {
                var (ox, oy, oz) = (Vector512.Create(lanes[i]), Vector512.Create(lanes[n + i]), Vector512.Create(lanes[2 * n + i]));
                Vector512<float> x = default, y = default, z = default, potential = default;
                for (var j = 0; j < px.Length; j++)
                {
                    var (dx, dy, dz) = (px[j] - ox, py[j] - oy, pz[j] - oz);
                    var square = Vector512.MultiplyAddEstimate(dx, dx, Vector512.MultiplyAddEstimate(dy, dy, dz * dz));
                    var whole = square + soft;
                    // 平方根の逆数の近似値を、ニュートン法で1回直すと、FP32 の桁まで合う。
                    var guess = Guess(whole);
                    var near = half * guess * (three - whole * guess * guess);
                    // 自分自身（同じ位置）からは、力もエネルギーも受けない。
                    near = Vector512.ConditionalSelect(Vector512.Equals(square, Vector512<float>.Zero), Vector512<float>.Zero, near);
                    var u = pw[j] * near;
                    var strength = u * near * near;
                    x = Vector512.MultiplyAddEstimate(dx, strength, x);
                    y = Vector512.MultiplyAddEstimate(dy, strength, y);
                    z = Vector512.MultiplyAddEstimate(dz, strength, z);
                    potential += u;
                }
                forces[i] = new(Vector512.Sum(x), Vector512.Sum(y), Vector512.Sum(z), Vector512.Sum(potential));
            }
        });
    }

    /// <summary>平方根の逆数の近似値。専用の命令があれば使う。</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Vector512<float> Guess(Vector512<float> v) =>
        Avx512F.IsSupported ? Avx512F.ReciprocalSqrt14(v)
        : Avx.IsSupported ? Vector512.Create(Avx.ReciprocalSqrt(v.GetLower()), Avx.ReciprocalSqrt(v.GetUpper()))
        : Vector512<float>.One / Vector512.Sqrt(v);
}
