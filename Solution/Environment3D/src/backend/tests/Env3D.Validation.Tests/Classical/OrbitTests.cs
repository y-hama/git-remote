using Env3D.Core.Mathematics;
using Env3D.Physics.Classical.Orbits;

namespace Env3D.Validation.Tests.Classical;

/// <summary>経路 B の積分器の検証 (設計 06 §7 の V06-1〜3)。単位は G = 1。</summary>
public sealed class OrbitTests
{
    /// <summary>2 体 (質量 m1, m2) を、長半径 a・離心率 e の楕円の近点から始める。重心は原点で静止。</summary>
    private static Particles TwoBody(double m1, double m2, double a, double e)
    {
        double mt = m1 + m2, r = a * (1 - e), v = Math.Sqrt(mt * (1 + e) / r);
        var x = new[] { new Vec3d(-m2 / mt * r, 0, 0), new Vec3d(m1 / mt * r, 0, 0) };
        var vel = new[] { new Vec3d(0, -m2 / mt * v, 0), new Vec3d(0, m1 / mt * v, 0) };
        return new Particles(x, vel, [m1, m2]);
    }

    /// <summary>V06-1: 離心率 0.5 の楕円軌道。周期 2π√(a³/GM) 後に元の位置へ戻る (相対誤差 1e-8、吉田の 4 次)。</summary>
    [Fact]
    public void V06_1_KeplerPeriod()
    {
        var p = TwoBody(1, 0.3, 1, 0.5);
        var g = new DirectGravity(1);
        double period = 2 * Math.PI * Math.Sqrt(1 / 1.3);
        var r0 = p.X[1] - p.X[0];
        const int steps = 20000;
        for (int k = 0; k < steps; k++) Symplectic.Yoshida4(p, g, period / steps);
        double err = ((p.X[1] - p.X[0]) - r0).Length / 1;
        Assert.True(err < 1e-8, $"1 周後の位置の差 / 長半径 = {err:E2}");
    }

    /// <summary>V06-2: 2 体を 1 万周。速度ベルレでエネルギーの相対誤差が漂流せず有界 (< 1e-6)。</summary>
    [Fact]
    public void V06_2_EnergyBoundedOverTenThousandOrbits()
    {
        var p = TwoBody(1, 1, 1, 0.1);
        var g = new DirectGravity(1);
        double period = 2 * Math.PI * Math.Sqrt(1 / 2.0);
        const int perOrbit = 4000;
        double h = period / perOrbit;
        double e0 = p.KineticEnergy() + g.Potential(p), worst = 0, worstEarly = 0, worstLate = 0;
        for (int orbit = 0; orbit < 10000; orbit++)
        {
            for (int k = 0; k < perOrbit; k++)
            {
                Symplectic.VelocityVerlet(p, g, h);
                // 軌道上のいろいろな位置で測る (周ごとに同じ位置だけだと振動が見えない)
                if ((orbit * perOrbit + k) % 97 != 0) continue;
                double rel = Math.Abs((p.KineticEnergy() + g.Potential(p) - e0) / e0);
                worst = Math.Max(worst, rel);
                if (orbit < 1000) worstEarly = Math.Max(worstEarly, rel);
                if (orbit >= 9000) worstLate = Math.Max(worstLate, rel);
            }
        }
        Assert.True(worst < 1e-6, $"エネルギーの相対誤差の最大 {worst:E2}");
        // 漂流しない: 終わりの 1000 周の誤差の振幅が、始めの 1000 周の 1.5 倍を超えない
        Assert.True(worstLate < 1.5 * worstEarly, $"始めの 1000 周 {worstEarly:E2}、終わりの 1000 周 {worstLate:E2}");
    }

    /// <summary>V06-3: 3 体の 8 の字解 (Chenciner と Montgomery 2000)。1 周期後に初期位置に戻る (1e-6)。</summary>
    [Fact]
    public void V06_3_FigureEight()
    {
        var x1 = new Vec3d(0.97000436, -0.24308753, 0);
        var v3 = new Vec3d(-0.93240737, -0.86473146, 0);
        var p = new Particles([x1, -1 * x1, Vec3d.Zero], [-0.5 * v3, -0.5 * v3, v3], [1, 1, 1]);
        var start = p.X.ToArray();
        var g = new DirectGravity(1);
        const double period = 6.3259139829;
        const int steps = 20000;
        for (int k = 0; k < steps; k++) Symplectic.Yoshida4(p, g, period / steps);
        double err = Enumerable.Range(0, 3).Max(i => (p.X[i] - start[i]).Length);
        Assert.True(err < 1e-6, $"1 周期後の位置の差 {err:E2}");
    }
}
