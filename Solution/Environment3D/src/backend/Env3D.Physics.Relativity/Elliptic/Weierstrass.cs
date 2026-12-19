namespace Env3D.Physics.Relativity.Elliptic;

/// <summary>
/// 実の不変量 g2, g3 のワイエルシュトラスの楕円関数 ℘(z) と ℘'(z) (実の z)。ヤコビの楕円関数で表す
/// (判別式 g2³ − 27 g3² &gt; 0: 3 つの実根 e1 &gt; e2 &gt; e3、&lt; 0: 実根 1 つ。Abramowitz &amp; Stegun 18.9)。
/// </summary>
public sealed class Weierstrass
{
    public double G2 { get; }
    public double G3 { get; }
    private readonly bool _threeReal;
    private readonly double _e, _scale, _m;   // 3 実根: e3, √(e1 − e3), m。1 実根: e2, √H2, m

    public Weierstrass(double g2, double g3)
    {
        G2 = g2; G3 = g3;
        double disc = g2 * g2 * g2 - 27 * g3 * g3;
        if (disc > 0)
        {
            // 4t³ − g2 t − g3 = 0 の 3 実根 (三角関数の解)
            double p = g2 / 12, r = Math.Sqrt(p), c = Math.Clamp(g3 / (8 * p * r), -1, 1), ang = Math.Acos(c) / 3;
            double e1 = 2 * r * Math.Cos(ang), e3 = 2 * r * Math.Cos(ang + 2 * Math.PI / 3), e2 = -e1 - e3;
            _threeReal = true;
            _e = e3; _scale = Math.Sqrt(e1 - e3); _m = (e2 - e3) / (e1 - e3);
        }
        else
        {
            // 実根 e2 = ∛(g3/8 + √(−disc/27)/8 ...) (カルダノ)
            double q = g3 / 8, s = Math.Sqrt(-disc / 27) / 8;
            double e2 = Math.Cbrt(q + s) + Math.Cbrt(q - s);
            double h2 = Math.Sqrt(3 * e2 * e2 - g2 / 4);
            _threeReal = false;
            _e = e2; _scale = Math.Sqrt(h2); _m = 0.5 - 3 * e2 / (4 * h2);
        }
    }

    /// <summary>℘(z) と ℘'(z)。</summary>
    public void Evaluate(double z, out double p, out double dp)
    {
        if (_threeReal)
        {
            double w2 = _scale * _scale;
            Jacobi.SnCnDn(_scale * z, _m, out double sn, out double cn, out double dn);
            p = _e + w2 / (sn * sn);
            dp = -2 * w2 * _scale * cn * dn / (sn * sn * sn);
        }
        else
        {
            double h2 = _scale * _scale;
            Jacobi.SnCnDn(2 * _scale * z, _m, out double sn, out double cn, out double dn);
            double d = 1 - cn;
            p = _e + h2 * (1 + cn) / d;
            dp = -4 * h2 * _scale * sn * dn / (d * d);
        }
    }
}
