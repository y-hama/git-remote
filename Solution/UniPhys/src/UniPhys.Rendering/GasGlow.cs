using ILGPU;
using ILGPU.Algorithms;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>
/// ブラックホールのまわりの熱い気体が出す電波（熱的なシンクロトロン放射）を、光の道すじに沿って足す。
/// 電波の強さは輝度温度で表し、画面で最も明るい色にする値を1とする。
/// </summary>
public static class GasGlow
{
    /// <summary>1つの格子の値の数。出す電波の強さ、周波数の比 x の 1/12 乗、温度、気体の動き（時間と3つの向き）。</summary>
    public const int Parts = 7;
    /// <summary>光線の1歩を、気体の中で分ける数。</summary>
    public const int Fineness = 4;
    private const double light = 299_792_458, electron = 9.1093837e-31, charge = 1.602176634e-19, boltzmann = 1.380649e-23, vacuum = 8.8541878e-12;

    /// <summary>放射と吸収の、光線に沿った合計。</summary>
    public readonly struct Sum(float glow, float left)
    {
        public readonly float Glow = glow, Left = left;
    }

    /// <summary>格子の値を、カーネルで使う形に直す。</summary>
    /// <param name="space">時間を逆にした時空。</param>
    /// <param name="length">カーネルの長さの単位 [m]。</param>
    public static float[] Table(GasFlow gas, KerrSpace space, double length)
    {
        var table = new float[gas.Cells.Length * Parts];
        Parallel.For(0, gas.Cells.Length, c =>
        {
            var cell = gas.Cells[c];
            if (cell.Time <= 0)
                return;
            var r = Math.Exp(gas.First + c % gas.Radial * gas.Step);
            var (sin, cos) = Math.SinCos((c / gas.Radial + 0.5) * Math.PI / gas.Polar);
            var at = new Vector3D(Math.Sqrt(r * r + space.Spin * space.Spin) * sin, 0, r * cos);
            var (time, flow) = space.ToRegular(at, cell.Time, cell.Flow * -1);
            // 位置の向きを X とする成分に直す。
            var turned = space.ToRegular(at);
            var (k, s) = (turned.X / Math.Sqrt(turned.X * turned.X + turned.Y * turned.Y), turned.Y / Math.Sqrt(turned.X * turned.X + turned.Y * turned.Y));
            (table[c * Parts + 3], table[c * Parts + 4], table[c * Parts + 5], table[c * Parts + 6]) = ((float)time, (float)(flow.X * k + flow.Y * s), (float)(flow.Y * k - flow.X * s), (float)flow.Z);
            table[c * Parts + 2] = (float)(cell.Heat * electron * light * light / boltzmann / gas.Full);
            var turning = charge * cell.Field / (2 * Math.PI * electron);
            // 冷たい電子や磁場の無い所からは、この周波数の電波は出ない。
            if (cell.Electrons <= 0 || cell.Heat < 0.05 || cell.Field <= 0)
                return;
            var strength = charge * charge / (4 * Math.PI * vacuum) * cell.Electrons / (Math.Sqrt(3) * light * Bessel(1 / cell.Heat));
            table[c * Parts] = (float)(strength * light * light / (2 * boltzmann * gas.Frequency) * length / gas.Full);
            table[c * Parts + 1] = (float)Math.Pow(2 * gas.Frequency / (3 * turning * cell.Heat * cell.Heat), 1.0 / 12);
        });
        return table;
    }

    /// <summary>変形ベッセル関数 K₂。</summary>
    public static double Bessel(double x)
    {
        // ∫ exp(−x cosh t) cosh 2t dt を台形則で求める。端で急に 0 になるので、少ない点でも正確になる。
        const double step = 0.1;
        var sum = 0.5 * Math.Exp(-x);
        for (var t = step; ; t += step)
        {
            var part = Math.Exp(-x * Math.Cosh(t)) * Math.Cosh(2 * t);
            sum += part;
            if (x * Math.Cosh(t) > 40)
                return sum * step;
        }
    }

    /// <summary>すべての向きに平均したシンクロトロン放射の、周波数による変わり方（Mahadevan ほか 1996）。root は、電子の温度と磁場で決まる周波数との比 x の 1/12 乗。</summary>
    internal static float Spectrum(float root)
    {
        var (two, three) = (root * root, root * root * root);
        return 4.0505f / two * (1f + 0.4f / three + 0.5316f / (three * three)) * XMath.Exp(-1.8899f * two * two);
    }

    /// <summary>光線の1歩の間に気体から加わる電波と、残る割合。</summary>
    /// <param name="shift">カメラの動きによる振動数の倍率。</param>
    public static Sum Through(Sum sum, KerrRay a, KerrRay b, float step, float shift, KerrData hole, ArrayView<float> table)
    {
        var (u, v) = (KerrRay.Velocity(a, hole) * step, KerrRay.Velocity(b, hole) * step);
        var (glow, left) = (sum.Glow, sum.Left);
        for (var q = 0; q < Fineness; q++)
        {
            var s = (q + 0.5f) / Fineness;
            var t = 1f - s;
            var x = a.X * (t * t * (1f + 2f * s)) + b.X * (s * s * (3f - 2f * s)) + u * (s * t * t) - v * (s * s * t);
            var p = a.P + (b.P - a.P) * s;
            var r = KerrRay.RadiusAt(x, hole.Spin);
            var i = (XMath.Log(r / hole.Mass) - hole.GasLow) / hole.GasStep;
            if (!(i > 0f && i < hole.GasRadial - 1))
                continue;
            var j = XMath.Clamp(XMath.Acos(XMath.Clamp(x.Z / r, -1f, 1f)) / XMath.PI * hole.GasPolar - 0.5f, 0f, hole.GasPolar - 1.001f);
            var (i0, j0) = ((int)i, (int)j);
            var (di, dj) = (i - i0, j - j0);
            var first = hole.GasFirst + (j0 * hole.GasRadial + i0) * Parts;
            var (row, w00, w10, w01, w11) = (hole.GasRadial * Parts, (1f - di) * (1f - dj), di * (1f - dj), (1f - di) * dj, di * dj);
            if (table[first] + table[first + Parts] + table[first + row] + table[first + row + Parts] <= 0f)
                continue;
            var time = At(table, first, 3, row, w00, w10, w01, w11);
            var (away, around, along) = (At(table, first, 4, row, w00, w10, w01, w11), At(table, first, 5, row, w00, w10, w01, w11), At(table, first, 6, row, w00, w10, w01, w11));
            var side = XMath.Max(XMath.Sqrt(x.X * x.X + x.Y * x.Y), 1e-12f);
            var (cos, sin) = (x.X / side, x.Y / side);
            var flow = new Float3(away * cos - around * sin, away * sin + around * cos, along);
            // 気体と一緒に動く人が見る振動数 ÷ カメラが見る振動数。
            var shifted = (hole.Energy * time - Float3.Dot(p, flow)) / shift;
            if (!(shifted > 1e-3f))
                continue;
            // 温度と磁場が大きく違う格子が隣り合うので、値ではなく、それぞれの格子が出す電波の間をつなぐ。
            var (emitted, depth) = (0f, 0f);
            var higher = XMath.Exp(XMath.Log(shifted) * (1f / 12f));
            for (var n = 0; n < 4; n++)
            {
                var cell = first + (n & 1) * Parts + (n >> 1) * row;
                if (!(table[cell] > 0f))
                    continue;
                var part = table[cell] * Spectrum(table[cell + 1] * higher) * ((n & 1) == 0 ? 1f - di : di) * (n < 2 ? 1f - dj : dj);
                emitted += part;
                // 吸収の割合は、出す電波が黒体の強さを超えないこと（キルヒホッフの法則）で決まる。
                depth += part / table[cell + 2];
            }
            var way = step / Fineness * shift;
            depth *= way;
            emitted *= way / shifted;
            var passed = XMath.Exp(-depth);
            glow += left * (depth > 1e-3f ? emitted / depth * (1f - passed) : emitted);
            left *= passed;
        }
        return new(glow, left);
    }

    private static float At(ArrayView<float> table, int first, int part, int row, float w00, float w10, float w01, float w11) =>
        table[first + part] * w00 + table[first + Parts + part] * w10 + table[first + row + part] * w01 + table[first + row + Parts + part] * w11;

    /// <summary>電波の強さを表す色。弱い順に、黒、赤、橙、黄、白。画面の値（sRGB）。</summary>
    public static Float3 Color(float glow) => new(XMath.Clamp(2f * glow, 0f, 1f), XMath.Clamp(2f * glow - 0.5f, 0f, 1f), XMath.Clamp(2f * glow - 1f, 0f, 1f));
}
