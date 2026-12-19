using Env3D.Core.Mathematics;
using Env3D.Physics.Relativity.Integration;
using Env3D.Physics.Relativity.Spacetime;
using Xunit.Abstractions;

namespace Env3D.Validation.Tests.Relativity;

/// <summary>V10-6 (極限の一致): r ≫ M で測地線がニュートンの軌道に近づき、差が M/r の 1 次で小さくなる。</summary>
public sealed class NewtonLimitTests(ITestOutputHelper output)
{
    /// <summary>
    /// 遠点 r0 から、ニュートンで離心率 0.5 の楕円になる速度で出した物体を、シュワルツシルトの測地線とニュートンの運動方程式で 1 周 (ニュートンの周期) 進め、
    /// 位置の差を r0 で割った値 δ を比べる。r0 = 1e3, 1e4, 1e5 M で δ が 10 分の 1 ずつ減り (M/r の 1 次)、δ (r0/M) が 1 周の近日点移動 6πM/p · (p/M)
    /// を主とする定数 (数十) に揃う。速度は座標時刻あたり (カー・シルト座標とニュートンの直交座標を同一視)。
    /// </summary>
    [Fact]
    public void V10_6_GeodesicApproachesNewtonianOrbit()
    {
        var st = new KerrSchild(1, 0);
        var scaled = new List<double>();
        double prev = double.NaN;
        Span<double> y = stackalloc double[8];
        foreach (double r0 in new[] { 1e3, 1e4, 1e5 })
        {
            // 遠点の速さ: v² = (M/a)(1 − e)/(1 + e)、a = r0/(1 + e)
            const double e = 0.5;
            double a = r0 / (1 + e), v = Math.Sqrt((1 - e) / (a * (1 + e))), period = 2 * Math.PI * Math.Pow(a, 1.5);
            var x0 = new Vec3d(r0, 0, 0); var v0 = new Vec3d(0, v, 0);
            var g = new Geodesic(st, 0, x0, Geodesic.FourVelocity(st, x0, v0));
            Assert.True(g.AdvanceToCoordinateTime(period, y));
            // ニュートン (G = M = 1)
            var n = new Dop853(6, static (t, s, d) =>
            {
                double r2 = s[0] * s[0] + s[1] * s[1] + s[2] * s[2], k = -1 / (r2 * Math.Sqrt(r2));
                d[0] = s[3]; d[1] = s[4]; d[2] = s[5]; d[3] = k * s[0]; d[4] = k * s[1]; d[5] = k * s[2];
            }, 0, [r0, 0, 0, 0, v, 0]) { RelativeTolerance = 1e-13, AbsoluteTolerance = 1e-13 * r0 };
            while (n.T < period) n.Step(period);
            double delta = new Vec3d(y[1] - n.Y[0], y[2] - n.Y[1], y[3] - n.Y[2]).Length / r0;
            double precession = 6 * Math.PI / (a * (1 - e * e));
            output.WriteLine($"r0 = {r0:E0} M: 位置の差 / r0 = {delta:E3}、× r0/M = {delta * r0:F2} (近日点移動 {precession:E2} rad/周)");
            if (!double.IsNaN(prev)) Assert.InRange(prev / delta, 8.5, 11.5);
            prev = delta;
            scaled.Add(delta * r0);
        }
        // M/r の 1 次の係数が r によらず揃う (最も遠い 2 つで 5% 以内)
        Assert.True(Math.Abs(scaled[2] / scaled[1] - 1) < 0.05, $"{scaled[1]} {scaled[2]}");
    }
}
