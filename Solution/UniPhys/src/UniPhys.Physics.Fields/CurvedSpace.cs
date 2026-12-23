using UniPhys.Core;

namespace UniPhys.Physics.Fields;

/// <summary>決まった時空の計量。時間と、3つめの座標（軸のまわりの角度）によらない。座標の順は (t, 1, 2, 3)。</summary>
/// <param name="At">座標 (1, 2) での、共変成分 g_{μν}（4×4）。</param>
public sealed record CurvedSpace(Func<double, double, double[,]> At)
{
    /// <summary>平らな空間の直交座標。</summary>
    public static CurvedSpace Flat { get; } = new((_, _) => new double[,] { { -1, 0, 0, 0 }, { 0, 1, 0, 0 }, { 0, 0, 1, 0 }, { 0, 0, 0, 1 } });

    /// <summary>
    /// 自転するブラックホール（Kerr 時空）。G = c = 質量 = 1 とする単位。座標は (ln r, θ, φ) で、
    /// 事象の地平面でも値が無限大にならない Kerr–Schild 座標を使う。
    /// </summary>
    /// <param name="spin">自転の角運動量 ÷ 質量の2乗。−1 より大きく 1 より小さい。</param>
    public static CurvedSpace Kerr(double spin) => new((x, polar) =>
    {
        var r = Math.Exp(x);
        var (sin, cos) = Math.SinCos(polar);
        var (s2, sigma) = (sin * sin, r * r + spin * spin * cos * cos);
        var b = 2 * r / sigma;
        var g = new double[4, 4];
        g[0, 0] = b - 1;
        g[0, 1] = g[1, 0] = b * r;
        g[0, 3] = g[3, 0] = -spin * b * s2;
        g[1, 1] = (1 + b) * r * r;
        g[1, 3] = g[3, 1] = -spin * s2 * (1 + b) * r;
        g[2, 2] = sigma;
        g[3, 3] = s2 * (sigma + spin * spin * s2 * (1 + b));
        return g;
    });

    /// <summary>4元速度の空間成分から、ソルバに渡す速度（空間の流れの分を除いたもの）を求める。</summary>
    public static Vector3D Relative(CurvedSpace space, double x, double y, Vector3D u)
    {
        var g = space.At(x, y);
        var inverse = CurvedSpace.Invert(g).Inverse;
        double[] v = [0, u.X, u.Y, u.Z];
        double b = 0, c = 1;
        for (var i = 1; i < 4; i++)
        {
            b += g[0, i] * v[i];
            for (var j = 1; j < 4; j++)
                c += g[i, j] * v[i] * v[j];
        }
        var root = Math.Sqrt(b * b - g[0, 0] * c);
        // 地平面の内側では g_tt > 0 になるので、割り算が 0 にならない形を使う。
        var t = b + root > 0 && g[0, 0] > -0.5 ? c / (root - b) : (b + root) / -g[0, 0];
        var shift = -t / inverse[0, 0];
        return new(u.X + shift * inverse[0, 1], u.Y + shift * inverse[0, 2], u.Z + shift * inverse[0, 3]);
    }

    /// <summary>4×4 の対称行列の逆行列と、行列式の符号を変えた値の平方根。</summary>
    public static (double[,] Inverse, double Volume) Invert(double[,] g)
    {
        var a = new double[4, 8];
        for (var i = 0; i < 4; i++)
        {
            for (var j = 0; j < 4; j++)
                a[i, j] = g[i, j];
            a[i, 4 + i] = 1;
        }
        var determinant = 1.0;
        for (var i = 0; i < 4; i++)
        {
            var best = i;
            for (var k = i + 1; k < 4; k++)
                if (Math.Abs(a[k, i]) > Math.Abs(a[best, i]))
                    best = k;
            if (best != i)
            {
                determinant = -determinant;
                for (var j = 0; j < 8; j++)
                    (a[i, j], a[best, j]) = (a[best, j], a[i, j]);
            }
            var pivot = a[i, i];
            determinant *= pivot;
            for (var j = 0; j < 8; j++)
                a[i, j] /= pivot;
            for (var k = 0; k < 4; k++)
                if (k != i && a[k, i] is not 0 and var f)
                    for (var j = 0; j < 8; j++)
                        a[k, j] -= f * a[i, j];
        }
        var inverse = new double[4, 4];
        for (var i = 0; i < 4; i++)
            for (var j = 0; j < 4; j++)
                inverse[i, j] = a[i, 4 + j];
        return (inverse, Math.Sqrt(-determinant));
    }
}
