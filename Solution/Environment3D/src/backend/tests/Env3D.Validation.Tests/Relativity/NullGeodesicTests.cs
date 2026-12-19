using Env3D.Core.Mathematics;
using Env3D.Physics.Relativity.Integration;
using Env3D.Physics.Relativity.Rays;
using Env3D.Physics.Relativity.Spacetime;
using Xunit.Abstractions;

namespace Env3D.Validation.Tests.Relativity;

/// <summary>S10-T04: カー時空の光の測地線の解析解 (KerrNullGeodesic)。</summary>
public sealed class NullGeodesicTests(ITestOutputHelper output)
{
    /// <summary>
    /// ミノ時間の方程式 r'' = R'(r)/2、(cosθ)'' = −(η + λ² − a²) cosθ − 2a² cos³θ を DOP853 (1e-13) で積んだ値と、
    /// 解析解の r(τ)・cosθ(τ) が、折り返し点を何度か越えた先まで 1e-9 (相対) で一致する。η &lt; 0 (極の近く) と a = 0 を含む。
    /// </summary>
    [Theory]
    [InlineData(0.9, 2.0, 20.0, 30.0, 1.2, -1, 1, 0.3)]
    [InlineData(0.9, -4.0, 15.0, 8.0, 0.6, 1, -1, 0.4)]
    [InlineData(0.0, 3.0, 22.0, 12.0, 1.0, -1, 1, 0.3)]
    [InlineData(0.99, 0.5, -0.05, 5.0, 0.3, 1, 1, 1.0)]
    [InlineData(0.6, -1.0, 40.0, 50.0, 2.0, -1, -1, 0.15)]
    public void MinoTime_MatchesOde(double a, double lambda, double eta, double r0, double theta0, int nuR, int nuTheta, double tauEnd)
    {
        var g = new KerrNullGeodesic(a, lambda, eta, r0, theta0, nuR, nuTheta);
        double c = Math.Cos(theta0), s = Math.Sin(theta0);
        double big = eta + a * a * c * c - lambda * lambda * c * c / (s * s);
        Assert.True(big >= 0 && g.Radial(r0) >= 0, "実の光線ではない");
        double k2 = eta + lambda * lambda - a * a;
        var ode = new Dop853(4, (t, y, d) =>
        {
            double r = y[0], x = y[2];
            d[0] = y[1]; d[1] = 0.5 * (4 * r * r * r + 2 * (a * a - eta - lambda * lambda) * r + 2 * (eta + (lambda - a) * (lambda - a)));
            d[2] = y[3]; d[3] = -k2 * x - 2 * a * a * x * x * x;
        }, 0, [r0, nuR * Math.Sqrt(g.Radial(r0)), c, -s * nuTheta * Math.Sqrt(big)]) { RelativeTolerance = 1e-13, AbsoluteTolerance = 1e-15 };
        double worstR = 0, worstC = 0;
        int turnsR = 0, turnsC = 0;
        double prevVr = ode.Y[1], prevVc = ode.Y[3];
        while (ode.T < tauEnd)
        {
            ode.Step(tauEnd);
            if (Math.Sign(ode.Y[1]) != Math.Sign(prevVr)) turnsR++;
            if (Math.Sign(ode.Y[3]) != Math.Sign(prevVc)) turnsC++;
            prevVr = ode.Y[1]; prevVc = ode.Y[3];
            worstR = Math.Max(worstR, Math.Abs(g.RadiusAt(ode.T) / ode.Y[0] - 1));
            worstC = Math.Max(worstC, Math.Abs(g.CosThetaAt(ode.T) - ode.Y[2]));
        }
        output.WriteLine($"a {a} λ {lambda} η {eta}: r の折り返し {turnsR} 回、θ の折り返し {turnsC} 回、r の差 {worstR:E2}、cosθ の差 {worstC:E2}");
        Assert.True(worstR < 1e-9, $"r {worstR:E2}");
        Assert.True(worstC < 1e-9, $"cosθ {worstC:E2}");
    }

    /// <summary>カー・シルトの直交座標の点・空間の向きから、E = 1 の光の 4 元運動量 k^μ (未来向き)。</summary>
    internal static double[] NullMomentum(KerrSchild st, Vec3d x, Vec3d n)
    {
        Span<double> g = stackalloc double[16];
        st.Metric(x, g);
        double A = g[0], B = 0, C = 0;
        Span<double> d = [n.X, n.Y, n.Z];
        for (int i = 0; i < 3; i++) { B += 2 * g[i + 1] * d[i]; for (int j = 0; j < 3; j++) C += g[4 * (i + 1) + j + 1] * d[i] * d[j]; }
        double disc = Math.Sqrt(B * B - 4 * A * C), kt = (-B - disc) / (2 * A);
        if (kt < 0) kt = (-B + disc) / (2 * A);
        double[] k = [kt, d[0], d[1], d[2]];
        Span<double> low = stackalloc double[4];
        st.Lower(x, k, low);
        double e = -low[0];
        for (int m = 0; m < 4; m++) k[m] /= e;
        return k;
    }

    /// <summary>カー・シルト (ingoing) の点をボイヤー・リンキストの (r, cosθ, φ, t) に。φ・t は r の関数の分だけずらす (定数は差を取ると消える)。</summary>
    internal static (double R, double Cos, double Phi, double T) ToBoyerLindquist(KerrSchild st, double t, Vec3d x)
    {
        double a = st.A, r = st.R(x), rp = 1 + Math.Sqrt(1 - a * a), rm = 1 - Math.Sqrt(1 - a * a);
        double phiKs = Math.Atan2(x.Y, x.X) + Math.Atan2(a, r);
        double phi = phiKs - (a == 0 ? 0 : a / (rp - rm) * Math.Log(Math.Abs((r - rp) / (r - rm))));
        double tb = t - 2 / (rp - rm) * (rp * Math.Log(Math.Abs(r - rp)) - rm * Math.Log(Math.Abs(r - rm)));
        return (r, x.Z / r, phi, tb);
    }

    /// <summary>
    /// V10-10: カー・シルトの直交座標で光の測地線 (アフィン径数、ミノ時間を一緒に積む) を DOP853 (1e-13) で積み、
    /// 同じミノ時間の位置を解析解と比べる。r・θ・φ・t の差がすべて 1e-8 M 以下 (φ は r sinθ を掛けた長さ)。
    /// </summary>
    [Theory]
    [InlineData(0.9, 20.0, 0.0, 5.0, -1.0, 0.35, -0.1)]
    [InlineData(0.9, -6.0, 12.0, -3.0, 0.2, -1.0, 0.45)]
    [InlineData(0.0, 15.0, 3.0, 0.0, -1.0, -0.1, 0.3)]
    [InlineData(0.5, 8.0, -8.0, 9.0, -0.3, 0.6, -0.7)]
    public void V10_10_AnalyticMatchesNumerical(double a, double x0, double y0, double z0, double nx, double ny, double nz)
    {
        var st = new KerrSchild(1, a);
        var x = new Vec3d(x0, y0, z0);
        var k = NullMomentum(st, x, new Vec3d(nx, ny, nz).Normalized());
        var (e, lz, q, _) = KerrInvariants.Of(st, x, k);
        double lambda = lz / e, eta = q / (e * e);
        var bl0 = ToBoyerLindquist(st, 0, x);
        // 始点の r・θ の向き (小さく進めて見る)
        double h = 1e-6, rN = st.R(x + h * new Vec3d(k[1], k[2], k[3])), cN = (z0 + h * k[3]) / rN;
        int nuR = rN > bl0.R ? 1 : -1, nuTh = cN < bl0.Cos ? 1 : -1;
        var g = new KerrNullGeodesic(a, lambda, eta, bl0.R, Math.Acos(bl0.Cos), nuR, nuTh);
        // 数値: 状態 (t, x, y, z, k^t, k^x, k^y, k^z, τ)
        var ode = new Dop853(9, (s, y, d) =>
        {
            var p = new Vec3d(y[1], y[2], y[3]);
            for (int m = 0; m < 4; m++) d[m] = y[4 + m];
            st.GeodesicAcceleration(p, y.Slice(4, 4), d.Slice(4, 4));
            double r = st.R(p);
            d[8] = 1 / (r * r + a * a * p.Z * p.Z / (r * r));
        }, 0, [0, x0, y0, z0, k[0], k[1], k[2], k[3], 0]) { RelativeTolerance = 1e-13, AbsoluteTolerance = 1e-14 };
        // 解析: 外へ半径 40 に出るまで (近点を越える)
        double tauEnd = g.FindRadius(40, 1, 1e-3);
        Assert.True(double.IsFinite(tauEnd), "半径 40 に出ない");
        while (ode.Y[8] < tauEnd) ode.Step();
        double lo = ode.TOld, hi = ode.T;
        Span<double> yy = stackalloc double[9];
        for (int it = 0; it < 200 && hi - lo > 1e-15 * hi; it++)
        {
            double mid = 0.5 * (lo + hi);
            ode.Interpolate(mid, yy);
            if (yy[8] < tauEnd) lo = mid; else hi = mid;
        }
        ode.Interpolate(hi, yy);
        var bl1 = ToBoyerLindquist(st, yy[0], new Vec3d(yy[1], yy[2], yy[3]));
        var (dphi, dt) = g.Advance(0, tauEnd, 32);
        double rA = g.RadiusAt(tauEnd), cA = g.CosThetaAt(tauEnd);
        double sinT = Math.Sqrt(1 - cA * cA);
        double dPhi = Math.IEEERemainder(bl0.Phi + dphi - bl1.Phi, 2 * Math.PI);
        double er = Math.Abs(rA - bl1.R), eth = rA * Math.Abs(Math.Acos(cA) - Math.Acos(bl1.Cos)), eph = rA * sinT * Math.Abs(dPhi), et = Math.Abs(bl0.T + dt - bl1.T);
        double rMin = g.RadialRoots().Where(r => r < bl0.R).DefaultIfEmpty(double.NaN).Max();
        output.WriteLine($"a {a}: λ {lambda:F4} η {eta:F4}、近点 {rMin:F4}、τ {tauEnd:F5}、φ の増分 {dphi:F6}: 差 r {er:E2}、θ {eth:E2}、φ {eph:E2}、t {et:E2}");
        Assert.True(er < 1e-8 && eth < 1e-8 && eph < 1e-8 && et < 1e-8, $"{er:E2} {eth:E2} {eph:E2} {et:E2}");
    }
}
