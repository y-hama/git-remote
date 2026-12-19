using System.Runtime.CompilerServices;

namespace Env3D.Physics.Classical.Orbits;

/// <summary>
/// 範囲が有限の軟化 (3 次のスプライン、Hernquist &amp; Katz 1989 / GADGET-2 の式)。距離 h (軟化の半径) より遠ければ厳密な 1/r²、近ければ
/// 質量を 3 次のスプラインの核関数で広げた分布どうしの力。プラマーの軟化は質量を遠くまで広げる (ε 内の外へ (3/2) ε²/D² の割合) ので、
/// 気体の星のように連続した分布の内側では重力が数 % 弱く出る (S09 の自己重力で確認)。
/// </summary>
public static class SplineSoftening
{
    /// <summary>r² と h から、加速度の係数 f (a = G m f r⃗) と 1 質量あたりの位置エネルギーの係数 φ (Φ = G m φ、φ ≤ 0)。</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void Pair(double r2, double h, out double f, out double phi)
    {
        double r = Math.Sqrt(r2);
        if (r >= h) { f = 1 / (r2 * r); phi = -1 / r; return; }
        double hi = 1 / h, u = r * hi, u2 = u * u, u3 = u2 * u, hi3 = hi * hi * hi;
        if (u < 0.5)
        {
            f = hi3 * (32.0 / 3 - 38.4 * u2 + 32 * u3);
            phi = hi * (-2.8 + 16.0 / 3 * u2 - 9.6 * u2 * u2 + 6.4 * u2 * u3);
        }
        else
        {
            f = hi3 * (64.0 / 3 - 48 * u + 38.4 * u2 - 32.0 / 3 * u3 - 1.0 / 15 / u3);
            phi = hi * (-3.2 + 1.0 / (15 * u) + 32.0 / 3 * u2 - 16 * u3 + 9.6 * u2 * u2 - 32.0 / 15 * u2 * u3);
        }
    }
}
