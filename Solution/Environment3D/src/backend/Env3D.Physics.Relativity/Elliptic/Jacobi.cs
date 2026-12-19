namespace Env3D.Physics.Relativity.Elliptic;

/// <summary>
/// ヤコビの楕円関数 sn・cn・dn (パラメータ m = k²、任意の実数の m。設計 10 §3.1)。
/// 降下ランデン変換 (算術幾何平均) による (Numerical Recipes の sncndn と同じ算法。m &gt; 1 は逆数の変換で m &lt; 1 に戻す)。
/// F(φ | m) の逆: sn(F(φ | m) | m) = sin φ。
/// </summary>
public static class Jacobi
{
    public static void SnCnDn(double u, double m, out double sn, out double cn, out double dn)
    {
        double emc = 1 - m;
        if (emc == 0)
        {
            cn = 1 / Math.Cosh(u); dn = cn; sn = Math.Tanh(u);
            return;
        }
        if (m > 1)
        {
            // 逆数の変換: sn(u | m) = sn(√m u | 1/m) / √m、cn(u | m) = dn(√m u | 1/m)、dn(u | m) = cn(√m u | 1/m)
            double r = Math.Sqrt(m);
            SnCnDn(u * r, 1 / m, out double s1, out double c1, out double d1);
            sn = s1 / r; cn = d1; dn = c1;
            return;
        }
        Span<double> em = stackalloc double[16], en = stackalloc double[16];
        double a = 1, c = 1;
        int l = 0;
        dn = 1;
        for (int i = 0; i < 16; i++)
        {
            l = i;
            em[i] = a;
            en[i] = emc = Math.Sqrt(emc);
            c = 0.5 * (a + emc);
            if (Math.Abs(a - emc) <= 1e-8 * a) break;
            emc *= a;
            a = c;
        }
        u *= c;
        sn = Math.Sin(u);
        cn = Math.Cos(u);
        if (sn != 0)
        {
            a = cn / sn;
            c *= a;
            for (int ii = l; ii >= 0; ii--)
            {
                double b = em[ii];
                a *= c;
                c *= dn;
                dn = (en[ii] + a) / (b + a);
                a = c / b;
            }
            a = 1 / Math.Sqrt(c * c + 1);
            sn = sn >= 0 ? a : -a;
            cn = c * sn;
        }
    }

    public static double Sn(double u, double m) { SnCnDn(u, m, out double sn, out _, out _); return sn; }
    public static double Cn(double u, double m) { SnCnDn(u, m, out _, out double cn, out _); return cn; }
    public static double Dn(double u, double m) { SnCnDn(u, m, out _, out _, out double dn); return dn; }
}
