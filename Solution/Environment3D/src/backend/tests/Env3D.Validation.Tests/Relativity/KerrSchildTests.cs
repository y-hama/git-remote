using Env3D.Core.Mathematics;
using Env3D.Physics.Relativity.Spacetime;
using Xunit.Abstractions;

namespace Env3D.Validation.Tests.Relativity;

/// <summary>S10-T01: カー・シルト計量とクリストッフェル記号。</summary>
public sealed class KerrSchildTests(ITestOutputHelper output)
{
    private static readonly Vec3d[] Points =
    [
        new(10, 0, 0), new(3.1, -2.2, 1.7), new(-4, 5, -6), new(0.3, 0.4, 2.5), new(1.2, 1.5, 0.05), new(30, -20, 45),
    ];

    /// <summary>g^μν g_νλ = δ、det g = −1 (デカルト型のカー・シルト座標の性質)、a = 0 で g_tt = −(1 − 2M/r)。</summary>
    [Theory]
    [InlineData(0.0)]
    [InlineData(0.6)]
    [InlineData(0.99)]
    public void InverseAndDeterminant(double a)
    {
        var st = new KerrSchild(1, a);
        Span<double> g = stackalloc double[16], gi = stackalloc double[16];
        double worst = 0, worstDet = 0;
        foreach (var p in Points)
        {
            st.Metric(p, g); st.InverseMetric(p, gi);
            for (int m = 0; m < 4; m++)
                for (int l = 0; l < 4; l++)
                {
                    double s = 0;
                    for (int n = 0; n < 4; n++) s += gi[4 * m + n] * g[4 * n + l];
                    worst = Math.Max(worst, Math.Abs(s - (m == l ? 1 : 0)));
                }
            worstDet = Math.Max(worstDet, Math.Abs(Det4(g) + 1));
            if (a == 0) Assert.Equal(-(1 - 2 / p.Length), g[0], 12);
        }
        output.WriteLine($"a = {a}: |g⁻¹g − I| {worst:E2}、|det g + 1| {worstDet:E2}");
        Assert.True(worst < 1e-12 && worstDet < 1e-12);
    }

    /// <summary>r が r⁴ − (ρ² − a²) r² − a² z² = 0 を満たす。</summary>
    [Fact]
    public void RadiusSolvesQuartic()
    {
        var st = new KerrSchild(1, 0.8);
        foreach (var p in Points)
        {
            double r = st.R(p), r2 = r * r;
            Assert.True(Math.Abs(r2 * r2 - (p.LengthSquared - 0.64) * r2 - 0.64 * p.Z * p.Z) < 1e-11 * Math.Max(1, p.LengthSquared * p.LengthSquared));
        }
    }

    /// <summary>クリストッフェル記号 (自動微分の解析の偏微分から) が、計量の 4 次の中心差分から作ったものと一致する (S10-T01 の完了条件)。</summary>
    [Theory]
    [InlineData(0.0)]
    [InlineData(0.9)]
    public void Christoffel_MatchesFiniteDifference(double a)
    {
        var st = new KerrSchild(1, a);
        Span<double> gam = stackalloc double[64], gi = stackalloc double[16], gp = stackalloc double[16], gm = stackalloc double[16],
            gp2 = stackalloc double[16], gm2 = stackalloc double[16], dgFd = stackalloc double[48], g = stackalloc double[16], dg = stackalloc double[48];
        double worst = 0, worstDg = 0;
        foreach (var p in Points)
        {
            double h = 1e-3 * Math.Max(1, p.Length);
            for (int k = 0; k < 3; k++)
            {
                var e = k == 0 ? new Vec3d(h, 0, 0) : k == 1 ? new Vec3d(0, h, 0) : new Vec3d(0, 0, h);
                st.Metric(p + e, gp); st.Metric(p - e, gm); st.Metric(p + 2 * e, gp2); st.Metric(p - 2 * e, gm2);
                for (int i = 0; i < 16; i++) dgFd[16 * k + i] = (8 * (gp[i] - gm[i]) - (gp2[i] - gm2[i])) / (12 * h);
            }
            st.Metric(p, g, dg);
            for (int i = 0; i < 48; i++) worstDg = Math.Max(worstDg, Math.Abs(dg[i] - dgFd[i]));
            st.Christoffel(p, gam);
            st.InverseMetric(p, gi);
            for (int mu = 0; mu < 4; mu++)
                for (int al = 0; al < 4; al++)
                    for (int be = 0; be < 4; be++)
                    {
                        double s = 0;
                        for (int nu = 0; nu < 4; nu++)
                        {
                            double d1 = al == 0 ? 0 : dgFd[16 * (al - 1) + 4 * nu + be], d2 = be == 0 ? 0 : dgFd[16 * (be - 1) + 4 * nu + al], d3 = nu == 0 ? 0 : dgFd[16 * (nu - 1) + 4 * al + be];
                            s += 0.5 * gi[4 * mu + nu] * (d1 + d2 - d3);
                        }
                        worst = Math.Max(worst, Math.Abs(gam[16 * mu + 4 * al + be] - s));
                    }
        }
        output.WriteLine($"a = {a}: ∂g の差 {worstDg:E2}、Γ の差 {worst:E2}");
        Assert.True(worstDg < 1e-8 && worst < 1e-8);
    }

    /// <summary>測地線の加速度 (縮約を先にした式) が −Γ^μ_αβ u^α u^β と一致する。</summary>
    [Fact]
    public void GeodesicAcceleration_MatchesChristoffelContraction()
    {
        var st = new KerrSchild(1, 0.7);
        Span<double> gam = stackalloc double[64], acc = stackalloc double[4];
        double[] u = [1.3, 0.2, -0.4, 0.1];
        foreach (var p in Points)
        {
            st.Christoffel(p, gam);
            st.GeodesicAcceleration(p, u, acc);
            for (int m = 0; m < 4; m++)
            {
                double s = 0;
                for (int a = 0; a < 4; a++) for (int b = 0; b < 4; b++) s -= gam[16 * m + 4 * a + b] * u[a] * u[b];
                Assert.True(Math.Abs(acc[m] - s) < 1e-13 * Math.Max(1, Math.Abs(s)), $"{m}: {acc[m]} {s}");
            }
        }
    }

    /// <summary>V10-7: 静止した放出体の重力赤方偏移 √(−g_tt) がシュワルツシルトで √(1 − 2M/r)、カーの赤道で √(1 − 2M/r) (z = 0 で H = M/r)。</summary>
    [Fact]
    public void V10_7_StaticRedshift()
    {
        Span<double> g = stackalloc double[16];
        foreach (double a in new[] { 0.0, 0.9 })
        {
            var st = new KerrSchild(1, a);
            foreach (double r in new[] { 2.5, 3.0, 6.0, 10.0, 100.0 })
            {
                var p = new Vec3d(Math.Sqrt(r * r + a * a), 0, 0);   // 赤道 (z = 0) の上で BL の r
                st.Metric(p, g);
                double z = Math.Sqrt(-g[0]), exact = Math.Sqrt(1 - 2 / r);
                Assert.True(Math.Abs(z - exact) < 1e-12, $"a {a} r {r}: {z} {exact}");
            }
        }
    }

    private static double Det4(ReadOnlySpan<double> m)
    {
        double s = 0;
        Span<double> sub = stackalloc double[9];
        for (int c = 0; c < 4; c++)
        {
            int k = 0;
            for (int r = 1; r < 4; r++) for (int cc = 0; cc < 4; cc++) if (cc != c) sub[k++] = m[4 * r + cc];
            double d3 = sub[0] * (sub[4] * sub[8] - sub[5] * sub[7]) - sub[1] * (sub[3] * sub[8] - sub[5] * sub[6]) + sub[2] * (sub[3] * sub[7] - sub[4] * sub[6]);
            s += (c % 2 == 0 ? 1 : -1) * m[c] * d3;
        }
        return s;
    }
}
