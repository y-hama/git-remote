using Env3D.Core.Mathematics;
using Env3D.Physics.Fluid.Sph;
using Xunit.Abstractions;

namespace Env3D.Validation.Tests.Fluid;

/// <summary>S09-T04 圧縮性 SPH (気体): V09-6 衝撃波管 (Sod)、保存則。</summary>
public sealed class CompressibleSphTests(ITestOutputHelper output)
{
    private const double Gamma = 1.4;

    /// <summary>
    /// x 方向の周期の管 [−1, 1) (y・z も周期)。x &lt; 0 が高圧 (ρ = 1, p = 1)、x ≥ 0 が低圧 (ρ = 0.125, p = 0.1)、速度 0。
    /// 粒子は同じ質量で、低圧側の間隔を 2 倍にする。境界は x = 0 と x = ±1 の 2 か所で、x ∈ [−0.5, 0.5] では t = 0.2 まで x = 0 の波だけが届く。
    /// </summary>
    private static CompressibleSphSolver Sod(int nLeft, out double d)
    {
        d = 1.0 / nLeft;
        int ny = 24;   // 断面 (高圧側の粒子の数。低圧側は半分)。周期の長さは近傍探索のセル 3 つ (低圧側の H = 6.4 d の 3 倍) 以上
        double ly = ny * d;
        var x = new List<Vec3d>(); var u = new List<double>();
        for (int k = 0; k < ny; k++) for (int j = 0; j < ny; j++) for (int i = 0; i < nLeft; i++)
        { x.Add(new Vec3d(-1 + (i + 0.5) * d, (j + 0.5) * d, (k + 0.5) * d)); u.Add(1 / ((Gamma - 1) * 1)); }
        double d2 = 2 * d;
        for (int k = 0; k < ny / 2; k++) for (int j = 0; j < ny / 2; j++) for (int i = 0; i < nLeft / 2; i++)
        { x.Add(new Vec3d((i + 0.5) * d2, (j + 0.5) * d2, (k + 0.5) * d2)); u.Add(0.1 / ((Gamma - 1) * 0.125)); }
        var m = new double[x.Count]; Array.Fill(m, d * d * d);
        return CompressibleSphSolver.Create([.. x], m, [.. u], Gamma, Vec3d.Zero, new PeriodicBox(new Vec3d(-1, 0, 0), new Vec3d(2, ly, ly)), initialH: 3.2 * d);
    }

    [Fact]
    public void V09_6_SodShockTube_MatchesExactSolution()
    {
        var s = Sod(100, out double d);
        double t = 0, tEnd = 0.2;
        int steps = 0;
        while (t < tEnd - 1e-12)
        {
            double dt = Math.Min(s.MaxStableDt(), tEnd - t);
            s.Step(dt); t += dt; steps++;
        }
        // x ∈ [−0.4, 0.4] を幅 d の区間に分け、区間の中の粒子の平均と厳密解 (区間の中心) を比べる。誤差は平均の絶対誤差 / 厳密解の幅
        int bins = (int)Math.Round(0.8 / d);
        var sum = new double[3, bins]; var cnt = new int[bins];
        for (int i = 0; i < s.Count; i++)
        {
            int b = (int)Math.Floor((s.X[i].X + 0.4) / d);
            if (b < 0 || b >= bins) continue;
            sum[0, b] += s.Rho[i]; sum[1, b] += s.Pressure[i]; sum[2, b] += s.V[i].X; cnt[b]++;
        }
        var names = new[] { "密度", "圧力", "速度" };
        var err = new double[3]; var lo = new double[3]; var hi = new double[3];
        for (int q = 0; q < 3; q++) { lo[q] = double.MaxValue; hi[q] = double.MinValue; }
        int used = 0;
        for (int b = 0; b < bins; b++)
        {
            if (cnt[b] == 0) continue;
            used++;
            double xc = -0.4 + (b + 0.5) * d;
            var ex = SodExact.At(xc / tEnd);
            var e = new[] { ex.Rho, ex.P, ex.U };
            for (int q = 0; q < 3; q++)
            {
                err[q] += Math.Abs(sum[q, b] / cnt[b] - e[q]);
                if (q == 0 && b % 4 == 0) output.WriteLine($"{xc:F3} ρ {sum[0, b] / cnt[b]:F4}/{e[0]:F4} p {sum[1, b] / cnt[b]:F4}/{e[1]:F4} u {sum[2, b] / cnt[b]:F4}/{e[2]:F4}");
                lo[q] = Math.Min(lo[q], e[q]); hi[q] = Math.Max(hi[q], e[q]);
            }
        }
        output.WriteLine($"粒子 {s.Count}、{steps} ステップ");
        var rels = new double[3];
        for (int q = 0; q < 3; q++)
        {
            rels[q] = err[q] / used / (hi[q] - lo[q]);
            output.WriteLine($"{names[q]}: 平均の誤差 {rels[q]:P2}");
        }
        for (int q = 0; q < 3; q++) Assert.True(rels[q] < 0.05, $"{names[q]} {rels[q]:P2}");
    }

    /// <summary>厳密解の値が文献 (Toro 2009 の表) と合う: p* = 0.30313、u* = 0.92745、衝撃波の速さ 1.7522。</summary>
    [Fact]
    public void SodExact_MatchesToro()
    {
        Assert.InRange(SodExact.PStar, 0.30313 - 1e-5, 0.30313 + 1e-5);
        Assert.InRange(SodExact.UStar, 0.92745 - 1e-5, 0.92745 + 1e-5);
        Assert.InRange(SodExact.Shock, 1.7522 - 1e-4, 1.7522 + 1e-4);
    }

    /// <summary>周期の箱で、運動量と全エネルギー (運動 + 内部) が保たれる (衝撃波で運動が熱に変わっても)。</summary>
    [Fact]
    public void SodShockTube_ConservesMomentumAndEnergy()
    {
        var s = Sod(40, out _);
        double e0 = s.KineticEnergy() + s.InternalEnergy();
        for (int k = 0; k < 40; k++) s.Step(s.MaxStableDt());
        double e1 = s.KineticEnergy() + s.InternalEnergy();
        output.WriteLine($"E {e0} → {e1}、運動 {s.KineticEnergy():G4}、運動量 {s.Momentum()}");
        Assert.True(s.KineticEnergy() > 1e-3 * e0, "流れていない");
        Assert.True(Math.Abs(e1 / e0 - 1) < 2e-3, $"{e1 / e0 - 1:E2}");
        Assert.True(s.Momentum().Length < 1e-10 * Math.Sqrt(e0), $"{s.Momentum()}");
    }

    /// <summary>同じ入力から 2 回計算すると同じ結果 (並列でも決定的)。</summary>
    [Fact]
    public void Deterministic()
    {
        var a = Sod(20, out _); var b = Sod(20, out _);
        for (int k = 0; k < 10; k++) { double dt = a.MaxStableDt(); a.Step(dt); b.Step(dt); }
        Assert.Equal(a.X, b.X);
        Assert.Equal(a.U, b.U);
    }
}

/// <summary>Sod の衝撃波管の厳密解 (Toro 2009 の Riemann 問題の解法、γ = 1.4、左 (1, 0, 1)、右 (0.125, 0, 0.1))。</summary>
internal static class SodExact
{
    private const double G = 1.4, RL = 1, PL = 1, RR = 0.125, PR = 0.1;
    private static readonly double CL = Math.Sqrt(G * PL / RL), CR = Math.Sqrt(G * PR / RR);
    public static readonly double PStar, UStar, RhoStarL, RhoStarR, Shock;

    static SodExact()
    {
        double p = 0.5 * (PL + PR);
        for (int it = 0; it < 100; it++)
        {
            var (fl, dl) = F(p, RL, PL, CL); var (fr, dr) = F(p, RR, PR, CR);
            double dp = (fl + fr) / (dl + dr);
            p = Math.Max(p - dp, 1e-8);
            if (Math.Abs(dp) < 1e-14) break;
        }
        PStar = p;
        UStar = 0.5 * (F(p, RR, PR, CR).F - F(p, RL, PL, CL).F);
        RhoStarL = RL * Math.Pow(PStar / PL, 1 / G);
        double r = PStar / PR, gm = (G - 1) / (G + 1);
        RhoStarR = RR * (r + gm) / (gm * r + 1);
        Shock = CR * Math.Sqrt((G + 1) / (2 * G) * r + (G - 1) / (2 * G));
    }

    private static (double F, double D) F(double p, double rk, double pk, double ck)
    {
        if (p > pk)
        {
            double a = 2 / ((G + 1) * rk), b = (G - 1) / (G + 1) * pk, s = Math.Sqrt(a / (p + b));
            return ((p - pk) * s, s * (1 - 0.5 * (p - pk) / (b + p)));
        }
        double e = (G - 1) / (2 * G);
        return (2 * ck / (G - 1) * (Math.Pow(p / pk, e) - 1), 1 / (rk * ck) * Math.Pow(p / pk, -(G + 1) / (2 * G)));
    }

    /// <summary>ξ = x / t での (ρ, u, p)。</summary>
    public static (double Rho, double U, double P) At(double xi)
    {
        double head = -CL, cStarL = CL * Math.Pow(PStar / PL, (G - 1) / (2 * G)), tail = UStar - cStarL;
        if (xi < head) return (RL, 0, PL);
        if (xi < tail)
        {
            double u = 2 / (G + 1) * (CL + xi), c = 2 / (G + 1) * CL - (G - 1) / (G + 1) * xi;
            double rho = RL * Math.Pow(c / CL, 2 / (G - 1));
            return (rho, u, PL * Math.Pow(c / CL, 2 * G / (G - 1)));
        }
        if (xi < UStar) return (RhoStarL, UStar, PStar);
        if (xi < Shock) return (RhoStarR, UStar, PStar);
        return (RR, 0, PR);
    }
}
