using Env3D.Physics.Relativity.Elliptic;
using Xunit.Abstractions;

namespace Env3D.Validation.Tests.Relativity;

/// <summary>S10-T04: カールソンの楕円積分とヤコビの楕円関数。</summary>
public sealed class EllipticTests(ITestOutputHelper output)
{
    /// <summary>Carlson (1995) の表の値と 1e-13 で一致する (p &lt; 0 の主値、R_C の y &lt; 0 を含む)。</summary>
    [Theory]
    [InlineData("RF", 1, 2, 0, 0, 1.3110287771461)]
    [InlineData("RF", 2, 3, 4, 0, 0.58408284167715)]
    [InlineData("RC", 0, 0.25, 0, 0, Math.PI)]
    [InlineData("RC", 2.25, 2, 0, 0, 0.69314718055995)]
    [InlineData("RC", 0.25, -2, 0, 0, 0.23104906018665)]
    [InlineData("RJ", 0, 1, 2, 3, 0.77688623778582)]
    [InlineData("RJ", 2, 3, 4, 5, 0.14297579667157)]
    [InlineData("RJ", 2, 3, 4, -0.5, 0.24723819703052)]
    [InlineData("RD", 0, 2, 1, 0, 1.7972103521034)]
    [InlineData("RD", 2, 3, 4, 0, 0.16510527294261)]
    public void Carlson_TableValues(string f, double x, double y, double z, double p, double expected)
    {
        double v = f switch
        {
            "RF" => Carlson.RF(x, y, z),
            "RC" => Carlson.RC(x, y),
            "RJ" => Carlson.RJ(x, y, z, p),
            _ => Carlson.RD(x, y, z),
        };
        output.WriteLine($"{f}({x}, {y}, {z}, {p}) = {v:R} (表 {expected})、差 {v / expected - 1:E2}");
        Assert.True(Math.Abs(v / expected - 1) < 1e-13, $"{v}");
    }

    /// <summary>ルジャンドルの関係 E K' + E' K − K K' = π/2 と、算術幾何平均の K = π / (2 AGM(1, √(1 − m))) (m &lt; 0 を含む) が 2e-15。</summary>
    [Fact]
    public void CompleteIntegrals_Identities()
    {
        foreach (double m in new[] { 1e-6, 0.1, 0.5, 0.9, 0.999 })
        {
            double l = Carlson.E(m) * Carlson.K(1 - m) + Carlson.E(1 - m) * Carlson.K(m) - Carlson.K(m) * Carlson.K(1 - m);
            Assert.True(Math.Abs(l / (Math.PI / 2) - 1) < 2e-15, $"m {m}: {l}");
        }
        foreach (double m in new[] { -10, -1, -0.1, 0, 0.3, 0.99 })
        {
            double a = 1, b = Math.Sqrt(1 - m);
            for (int i = 0; i < 40; i++) (a, b) = (0.5 * (a + b), Math.Sqrt(a * b));
            double k = Math.PI / (2 * a);
            Assert.True(Math.Abs(Carlson.K(m) / k - 1) < 2e-15, $"m {m}: {Carlson.K(m)} {k}");
        }
    }

    private static double Simpson(Func<double, double> f, double a, double b, int n = 20000)
    {
        double h = (b - a) / n, s = f(a) + f(b);
        for (int i = 1; i < n; i++) s += f(a + i * h) * (i % 2 == 1 ? 4 : 2);
        return s * h / 3;
    }

    /// <summary>不完全な F・E・Π が数値積分 (シンプソン 2 万区間) と 1e-12 で一致する (m &lt; 0、φ &gt; π/2、φ &lt; 0、n &lt; 0 と 0 &lt; n を含む)。</summary>
    [Theory]
    [InlineData(0.7, 0.5, 0.3)]
    [InlineData(1.4, 0.95, -2.0)]
    [InlineData(2.6, -3.0, 0.5)]
    [InlineData(-4.0, 0.3, -0.7)]
    [InlineData(5.5, -0.4, 0.9)]
    [InlineData(0.5, 2.5, 1.8)]
    public void Incomplete_MatchQuadrature(double phi, double m, double n)
    {
        double f = Simpson(t => 1 / Math.Sqrt(1 - m * Math.Sin(t) * Math.Sin(t)), 0, phi);
        double e = Simpson(t => Math.Sqrt(1 - m * Math.Sin(t) * Math.Sin(t)), 0, phi);
        double p = Simpson(t => 1 / ((1 - n * Math.Sin(t) * Math.Sin(t)) * Math.Sqrt(1 - m * Math.Sin(t) * Math.Sin(t))), 0, phi);
        double ef = Carlson.F(phi, m) / f - 1, ee = Carlson.E(phi, m) / e - 1, ep = Carlson.Pi(n, phi, m) / p - 1;
        output.WriteLine($"φ {phi} m {m} n {n}: F {ef:E2}、E {ee:E2}、Π {ep:E2}");
        Assert.True(Math.Abs(ef) < 1e-12 && Math.Abs(ee) < 1e-12 && Math.Abs(ep) < 1e-12);
    }

    /// <summary>sn(F(φ | m) | m) = sin φ、cn = cos φ、dn = √(1 − m sin²φ) が 1e-14 (m &lt; 0、1 に近い m、m &gt; 1 を含む)。</summary>
    [Theory]
    [InlineData(-25.0)]
    [InlineData(-0.5)]
    [InlineData(0.0)]
    [InlineData(0.3)]
    [InlineData(0.9)]
    [InlineData(0.999999)]
    [InlineData(2.0)]
    public void Jacobi_InvertsF(double m)
    {
        double worst = 0;
        double maxPhi = m > 1 ? Math.Asin(1 / Math.Sqrt(m)) * 0.999 : 7;
        for (int i = -40; i <= 40; i++)
        {
            double phi = maxPhi * i / 40;
            Jacobi.SnCnDn(Carlson.F(phi, m), m, out double sn, out double cn, out double dn);
            double s = Math.Sin(phi);
            worst = Math.Max(worst, Math.Max(Math.Abs(sn - s), Math.Max(Math.Abs(cn - Math.Cos(phi)), Math.Abs(dn - Math.Sqrt(1 - m * s * s)))));
        }
        output.WriteLine($"m {m}: 最大の差 {worst:E2}");
        Assert.True(worst < 1e-14, $"{worst:E2}");
    }
}
