namespace Env3D.Physics.Relativity.Elliptic;

/// <summary>
/// カールソンの対称形式の楕円積分 R_F・R_D・R_J・R_C と、ルジャンドル形式 F・E・Π (設計 10 §3.1、Carlson 1995 の複製の定理による算法)。
/// 相対誤差は倍精度の丸めの数倍。Π の特性 n は「1 − n sin²φ」の約束 (Gralla &amp; Lupsasca 2020 と同じ)。
/// </summary>
public static class Carlson
{
    /// <summary>算法の打ち切りの相対誤差 (Carlson 1995 の r)。</summary>
    private const double R = 1e-16;
    private static readonly double QF = Math.Pow(3 * R, -1.0 / 6), QD = Math.Pow(R / 4, -1.0 / 6), QC = Math.Pow(3 * R, -1.0 / 8);

    /// <summary>R_F(x, y, z) = ½ ∫₀^∞ dt / √((t+x)(t+y)(t+z))。x, y, z ≥ 0、0 は高々 1 個。</summary>
    public static double RF(double x, double y, double z)
    {
        double a0 = (x + y + z) / 3, a = a0, x0 = x, y0 = y;
        double q = QF * Math.Max(Math.Abs(a0 - x), Math.Max(Math.Abs(a0 - y), Math.Abs(a0 - z)));
        double f = 1;
        for (int n = 0; n < 100 && q * f >= Math.Abs(a); n++)
        {
            double sx = Math.Sqrt(x), sy = Math.Sqrt(y), sz = Math.Sqrt(z), l = sx * sy + sx * sz + sy * sz;
            a = 0.25 * (a + l); x = 0.25 * (x + l); y = 0.25 * (y + l); z = 0.25 * (z + l);
            f *= 0.25;
        }
        double X = (a0 - x0) * f / a, Y = (a0 - y0) * f / a, Z = -X - Y;
        double e2 = X * Y - Z * Z, e3 = X * Y * Z;
        return (1 - e2 / 10 + e3 / 14 + e2 * e2 / 24 - 3 * e2 * e3 / 44) / Math.Sqrt(a);
    }

    /// <summary>R_D(x, y, z) = R_J(x, y, z, z)。x, y ≥ 0 (0 は高々 1 個)、z &gt; 0。</summary>
    public static double RD(double x, double y, double z)
    {
        double a0 = (x + y + 3 * z) / 5, a = a0, x0 = x, y0 = y;
        double q = QD * Math.Max(Math.Abs(a0 - x), Math.Max(Math.Abs(a0 - y), Math.Abs(a0 - z)));
        double f = 1, sum = 0;
        for (int n = 0; n < 100 && q * f >= Math.Abs(a); n++)
        {
            double sx = Math.Sqrt(x), sy = Math.Sqrt(y), sz = Math.Sqrt(z), l = sx * sy + sx * sz + sy * sz;
            sum += f / (sz * (z + l));
            a = 0.25 * (a + l); x = 0.25 * (x + l); y = 0.25 * (y + l); z = 0.25 * (z + l);
            f *= 0.25;
        }
        double X = (a0 - x0) * f / a, Y = (a0 - y0) * f / a, Z = -(X + Y) / 3;
        double xy = X * Y, z2 = Z * Z;
        double e2 = xy - 6 * z2, e3 = (3 * xy - 8 * z2) * Z, e4 = 3 * (xy - z2) * z2, e5 = xy * z2 * Z;
        double s = 1 - 3 * e2 / 14 + e3 / 6 + 9 * e2 * e2 / 88 - 3 * e4 / 22 - 9 * e2 * e3 / 52 + 3 * e5 / 26;
        return f * s / (a * Math.Sqrt(a)) + 3 * sum;
    }

    /// <summary>R_C(x, y) = R_F(x, y, y)。y &lt; 0 はコーシーの主値。</summary>
    public static double RC(double x, double y)
    {
        if (y < 0) return Math.Sqrt(x / (x - y)) * RC(x - y, -y);
        double a0 = (x + 2 * y) / 3, a = a0, y0 = y;
        double q = QC * Math.Abs(a0 - x);
        double f = 1;
        for (int n = 0; n < 100 && q * f >= Math.Abs(a); n++)
        {
            double l = 2 * Math.Sqrt(x) * Math.Sqrt(y) + y;
            a = 0.25 * (a + l); x = 0.25 * (x + l); y = 0.25 * (y + l);
            f *= 0.25;
        }
        double s = (y0 - a0) * f / a;
        return (1 + s * s * (3.0 / 10 + s * (1.0 / 7 + s * (3.0 / 8 + s * (9.0 / 22 + s * (159.0 / 208 + s * 9.0 / 8)))))) / Math.Sqrt(a);
    }

    /// <summary>R_J(x, y, z, p) = (3/2) ∫₀^∞ dt / ((t+p) √((t+x)(t+y)(t+z)))。p &lt; 0 はコーシーの主値 (Carlson 1995 の変換)。</summary>
    public static double RJ(double x, double y, double z, double p)
    {
        if (p > 0) return RJPositive(x, y, z, p);
        double xt = Math.Min(x, Math.Min(y, z)), zt = Math.Max(x, Math.Max(y, z)), yt = x + y + z - xt - zt;
        double a = 1 / (yt - p), b = a * (zt - yt) * (yt - xt), pt = yt + b;
        double rho = xt * zt / yt, tau = p * pt / yt;
        return a * (b * RJPositive(xt, yt, zt, pt) + 3 * (RC(rho, tau) - RF(xt, yt, zt)));
    }

    private static double RJPositive(double x, double y, double z, double p)
    {
        double a0 = (x + y + z + 2 * p) / 5, a = a0, x0 = x, y0 = y, z0 = z;
        double delta = (p - x) * (p - y) * (p - z);
        double q = QD * Math.Max(Math.Max(Math.Abs(a0 - x), Math.Abs(a0 - y)), Math.Max(Math.Abs(a0 - z), Math.Abs(a0 - p)));
        double f = 1, f3 = 1, sum = 0;
        for (int n = 0; n < 100 && q * f >= Math.Abs(a); n++)
        {
            double sx = Math.Sqrt(x), sy = Math.Sqrt(y), sz = Math.Sqrt(z), sp = Math.Sqrt(p);
            double l = sx * sy + sx * sz + sy * sz;
            double d = (sp + sx) * (sp + sy) * (sp + sz), e = f3 * delta / (d * d);
            sum += f / d * RC(1, 1 + e);
            a = 0.25 * (a + l); x = 0.25 * (x + l); y = 0.25 * (y + l); z = 0.25 * (z + l); p = 0.25 * (p + l);
            f *= 0.25; f3 *= 1.0 / 64;
        }
        double X = (a0 - x0) * f / a, Y = (a0 - y0) * f / a, Z = (a0 - z0) * f / a, P = -(X + Y + Z) / 2;
        double p2 = P * P;
        double e2 = X * Y + X * Z + Y * Z - 3 * p2, e3 = X * Y * Z + 2 * e2 * P + 4 * p2 * P, e4 = (2 * X * Y * Z + e2 * P + 3 * p2 * P) * P, e5 = X * Y * Z * p2;
        double s = 1 - 3 * e2 / 14 + e3 / 6 + 9 * e2 * e2 / 88 - 3 * e4 / 22 - 9 * e2 * e3 / 52 + 3 * e5 / 26;
        return f * s / (a * Math.Sqrt(a)) + 6 * sum;
    }

    // ---- ルジャンドル形式 (パラメータ m = k²。m &lt; 0 も可、φ は任意の実数: 周期で延ばす) ----

    /// <summary>第 1 種の完全楕円積分 K(m) (m &lt; 1)。</summary>
    public static double K(double m) => RF(0, 1 - m, 1);

    /// <summary>第 2 種の完全楕円積分 E(m) (m ≤ 1)。</summary>
    public static double E(double m) => RF(0, 1 - m, 1) - m / 3 * RD(0, 1 - m, 1);

    /// <summary>第 3 種の完全楕円積分 Π(n | m) = ∫₀^{π/2} dθ / ((1 − n sin²θ) √(1 − m sin²θ)) (n &gt; 1 は主値)。</summary>
    public static double Pi(double n, double m) => RF(0, 1 - m, 1) + n / 3 * RJ(0, 1 - m, 1, 1 - n);

    /// <summary>φ を π の倍数の部分 kπ と残り (|φ'| ≤ π/2) に分ける。</summary>
    private static (double K, double Phi) Reduce(double phi)
    {
        double k = Math.Round(phi / Math.PI);
        return (k, phi - k * Math.PI);
    }

    /// <summary>第 1 種の楕円積分 F(φ | m) = ∫₀^φ dθ / √(1 − m sin²θ)。</summary>
    public static double F(double phi, double m)
    {
        var (k, p) = Reduce(phi);
        double s = Math.Sin(p), c = Math.Cos(p);
        double v = s * RF(c * c, 1 - m * s * s, 1);
        return k == 0 ? v : v + 2 * k * K(m);
    }

    /// <summary>第 2 種の楕円積分 E(φ | m) = ∫₀^φ √(1 − m sin²θ) dθ。</summary>
    public static double E(double phi, double m)
    {
        var (k, p) = Reduce(phi);
        double s = Math.Sin(p), c = Math.Cos(p), c2 = c * c, d2 = 1 - m * s * s;
        double v = s * RF(c2, d2, 1) - m / 3 * s * s * s * RD(c2, d2, 1);
        return k == 0 ? v : v + 2 * k * E(m);
    }

    /// <summary>第 3 種の楕円積分 Π(n; φ | m) = ∫₀^φ dθ / ((1 − n sin²θ) √(1 − m sin²θ))。1 − n sin²θ が区間の中で 0 になるときは主値。</summary>
    public static double Pi(double n, double phi, double m)
    {
        var (k, p) = Reduce(phi);
        double s = Math.Sin(p), c = Math.Cos(p), c2 = c * c, d2 = 1 - m * s * s, s2 = s * s;
        double v = s * RF(c2, d2, 1) + n / 3 * s * s2 * RJ(c2, d2, 1, 1 - n * s2);
        return k == 0 ? v : v + 2 * k * Pi(n, m);
    }
}
