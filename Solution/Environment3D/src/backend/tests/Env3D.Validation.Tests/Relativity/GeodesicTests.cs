using Env3D.Core.Mathematics;
using Env3D.Physics.Relativity.Integration;
using Env3D.Physics.Relativity.Spacetime;
using Xunit.Abstractions;

namespace Env3D.Validation.Tests.Relativity;

/// <summary>S10-T02: カー時空の測地線 (M = 1)。</summary>
public sealed class GeodesicTests(ITestOutputHelper output)
{
    /// <summary>赤道の順行の円軌道 (BL の半径 r) の 4 元速度。角速度 Ω = √M / (r^{3/2} + a √M) は BL でもカー・シルトでも同じ (座標の違いは r だけの関数)。</summary>
    internal static (Vec3d X, double[] U) Circular(KerrSchild st, double r)
    {
        double a = st.A, om = 1 / (Math.Pow(r, 1.5) + a);
        var x = new Vec3d(Math.Sqrt(r * r + a * a), 0, 0);
        return (x, Geodesic.FourVelocity(st, x, new Vec3d(0, om * x.X, 0)));
    }

    /// <summary>円軌道のエネルギー (Bardeen, Press, Teukolsky 1972): E = (r^{3/2} − 2 r^{1/2} + a) / (r^{3/4} √(r^{3/2} − 3 r^{1/2} + 2a))。</summary>
    internal static double CircularEnergy(double r, double a) => (Math.Pow(r, 1.5) - 2 * Math.Sqrt(r) + a) / (Math.Pow(r, 0.75) * Math.Sqrt(Math.Pow(r, 1.5) - 3 * Math.Sqrt(r) + 2 * a));

    /// <summary>Bardeen らの最内安定円軌道 (順行)。</summary>
    internal static double IscoBardeen(double a)
    {
        double z1 = 1 + Math.Cbrt(1 - a * a) * (Math.Cbrt(1 + a) + Math.Cbrt(1 - a)), z2 = Math.Sqrt(3 * a * a + z1 * z1);
        return 3 + z2 - Math.Sqrt((3 - z1) * (3 + z1 + 2 * z2));
    }

    /// <summary>
    /// V10-1: カー・シルトの計量から作った円軌道のエネルギー −u_t が BPT の式と一致し (1e-12)、その最小 (最内安定円軌道) の半径が
    /// シュワルツシルトで 6M、a = 0.9 で Bardeen らの式の値と 1e-6 で一致する (dE/dr = 0 を計量だけから二分法で解く)。
    /// </summary>
    [Theory]
    [InlineData(0.0)]
    [InlineData(0.5)]
    [InlineData(0.9)]
    public void V10_1_Isco(double a)
    {
        var st = new KerrSchild(1, a);
        double E(double r) { var (x, u) = Circular(st, r); return KerrInvariants.Of(st, x, u).E; }
        foreach (double r in new[] { 4.0, 6.0, 10.0, 50.0 })
            if (r > IscoBardeen(a) * 0.7) Assert.True(Math.Abs(E(r) - CircularEnergy(r, a)) < 1e-12, $"r {r}: {E(r)} {CircularEnergy(r, a)}");
        // dE/dr (中心差分、h = 1e-4: 打ち切りは h² E''' ~ 1e-9 で根の位置には 1e-9 以下)
        double dE(double r) { const double h = 1e-4; return (E(r + h) - E(r - h)) / (2 * h); }
        double lo = 2.0, hi = 8.0;
        if (a == 0) lo = 4;
        for (int it = 0; it < 80; it++) { double mid = 0.5 * (lo + hi); if (dE(mid) < 0) lo = mid; else hi = mid; }
        double isco = 0.5 * (lo + hi), exact = IscoBardeen(a);
        output.WriteLine($"a = {a}: ISCO {isco:F9} (Bardeen {exact:F9})、差 {isco - exact:E2}");
        Assert.True(Math.Abs(isco - exact) < 1e-6);
        if (a == 0) Assert.True(Math.Abs(isco - 6) < 1e-6);
    }

    /// <summary>
    /// V10-1 (安定性): シュワルツシルトの円軌道に小さな内向きの速度 (u^x = −1e-4 u^t) を足すと、r = 6.6 では 100 周の間 r が 6.3〜6.9 に留まり、
    /// r = 5.5 (最内安定円軌道の内側の不安定な円軌道) では落ちて地平線を越える。ISCO のすぐ外 (6.2) は谷が浅く、1e-3 の速度で落ちる。
    /// </summary>
    [Fact]
    public void V10_1_StabilityAroundIsco()
    {
        var st = new KerrSchild(1);
        (bool Captured, double RMin, double RMax) Run(double r0)
        {
            var (x, u) = Circular(st, r0);
            u[1] = -1e-4 * u[0];   // 内向き (内側の不安定な円軌道は、外向きに押すと外側の安定な谷に捕まる)
            var geo = new Geodesic(st, 0, x, u);
            double period = 2 * Math.PI * Math.Pow(r0, 1.5), rMin = r0, rMax = r0;
            while (geo.State[0] < 100 * period)
            {
                if (!geo.Step()) return (true, rMin, rMax);
                double r = st.R(new Vec3d(geo.State[1], geo.State[2], geo.State[3]));
                rMin = Math.Min(rMin, r); rMax = Math.Max(rMax, r);
            }
            return (false, rMin, rMax);
        }
        var stable = Run(6.6); var unstable = Run(5.5);
        output.WriteLine($"r = 6.6: 落ちた {stable.Captured}、r {stable.RMin:F4}〜{stable.RMax:F4}。r = 5.5: 落ちた {unstable.Captured}、最小 {unstable.RMin:F4}");
        Assert.False(stable.Captured);
        Assert.True(stable.RMin > 6.3 && stable.RMax < 6.9);
        Assert.True(unstable.Captured);
    }

    /// <summary>シュワルツシルトの近日点移動の厳密な値: Δφ = 4 K(k) / √(2M (u₃ − u₁)) − 2π、k² = (u₂ − u₁)/(u₃ − u₁) (u = 1/r、u₁ + u₂ + u₃ = 1/(2M))。K は算術幾何平均から。</summary>
    internal static double ExactPrecession(double p, double e)
    {
        double u1 = (1 - e) / p, u2 = (1 + e) / p, u3 = 0.5 - u1 - u2, k2 = (u2 - u1) / (u3 - u1);
        double ag = 1, bg = Math.Sqrt(1 - k2);
        for (int i = 0; i < 40; i++) { double an = 0.5 * (ag + bg); bg = Math.Sqrt(ag * bg); ag = an; }
        double kk = Math.PI / (2 * ag);
        return 4 * kk / Math.Sqrt(2 * (u3 - u1)) - 2 * Math.PI;
    }

    /// <summary>
    /// 半直弦 p・離心率 e のシュワルツシルトの束縛軌道を遠日点から始め、近日点ごとの角度を測る (近日点は dr/dτ の符号の変わり目を密な出力で詰める)。
    /// 遠日点では u^r = 0 なのでカー・シルトの u^t は BL と同じ E / (1 − 2/r)、u^φ = L / r²。
    /// </summary>
    internal static double MeasurePrecession(double p, double e, int orbits, out double energyDrift)
    {
        var st = new KerrSchild(1);
        double l = p / Math.Sqrt(p - 3 - e * e), en = Math.Sqrt(((p - 2) * (p - 2) - 4 * e * e) / (p * (p - 3 - e * e))), ra = p / (1 - e);
        double[] u = [en / (1 - 2 / ra), 0, l / ra, 0];
        var geo = new Geodesic(st, 0, new Vec3d(ra, 0, 0), u, 1e-13, 1e-15);
        double e0 = KerrInvariants.Of(st, new Vec3d(ra, 0, 0), u).E;
        double RDot(ReadOnlySpan<double> s) => s[1] * s[5] + s[2] * s[6] + s[3] * s[7];   // r dr/dτ (a = 0 では r² = x² + y² + z²)
        var peri = new List<double>();
        double phiPrev = 0, unwrap = 0;
        Span<double> s = stackalloc double[8];
        while (peri.Count < orbits + 1)
        {
            double rdPrev = RDot(geo.State);
            Assert.True(geo.Step());
            double phi = Math.Atan2(geo.State[2], geo.State[1]);
            if (phi - phiPrev < -Math.PI) unwrap += 2 * Math.PI;
            phiPrev = phi;
            if (rdPrev < 0 && RDot(geo.State) >= 0)
            {
                double lo = geo.Integrator.TOld, hi = geo.Tau;
                for (int it = 0; it < 100; it++) { double mid = 0.5 * (lo + hi); geo.Interpolate(mid, s); if (RDot(s) < 0) lo = mid; else hi = mid; }
                geo.Interpolate(hi, s);
                double ph = Math.Atan2(s[2], s[1]);
                // s は今の刻みの中なので、巻き数は刻みの終わりと同じ (近日点の近くで ±π をまたぐ場合を直す)
                double full = ph + unwrap;
                if (full - (phi + unwrap) > Math.PI) full -= 2 * Math.PI; else if (full - (phi + unwrap) < -Math.PI) full += 2 * Math.PI;
                peri.Add(full);
            }
        }
        var st2 = geo.State;
        energyDrift = Math.Abs(KerrInvariants.Of(st, new Vec3d(st2[1], st2[2], st2[3]), st2[4..]).E - e0);
        return (peri[^1] - peri[0]) / orbits - 2 * Math.PI;
    }

    /// <summary>
    /// V10-2: 近日点移動が厳密な値 (楕円積分) と 1e-4 で一致する。弱い重力 (p = 1000) では主要次の 6πM/p (p = a(1 − e²)) とも O(M/p) の補正の範囲で一致し、
    /// 強い重力 (p = 10、移動は 1 周で約 2 rad) でも厳密な値と一致する。
    /// </summary>
    [Theory]
    [InlineData(1000.0, 0.3, 3)]
    [InlineData(10.0, 0.5, 20)]
    [InlineData(7.0, 0.2, 20)]
    public void V10_2_PerihelionPrecession(double p, double e, int orbits)
    {
        double num = MeasurePrecession(p, e, orbits, out double de), exact = ExactPrecession(p, e), lead = 6 * Math.PI / p;
        output.WriteLine($"p = {p}, e = {e}: 移動 {num:E10} (厳密 {exact:E10}、相対差 {num / exact - 1:E2})、主要次 6π/p {lead:E6} ({exact / lead - 1:E2})、E のずれ {de:E2}");
        Assert.True(Math.Abs(num / exact - 1) < 1e-4);
        if (p >= 1000) Assert.True(Math.Abs(exact / lead - 1) < 10 / p);
    }

    /// <summary>
    /// V10-5: a = 0.9 のカー時空の傾いた離心軌道 (r 約 6〜14、カーター定数 Q ≠ 0) で、E・L_z・Q・規格化が N 周の間 1e-10 以内に保たれる。
    /// </summary>
    [Fact]
    public void V10_5_ConservedQuantities_Kerr()
    {
        int orbits = 10000;
        var st = new KerrSchild(1, 0.9);
        var x0 = new Vec3d(14, 0, 0);
        var u0 = Geodesic.FourVelocity(st, x0, new Vec3d(0, 0.18, 0.12));
        var geo = new Geodesic(st, 0, x0, u0, 1e-14, 1e-16);
        var (e0, l0, q0, n0) = KerrInvariants.Of(st, x0, u0);
        output.WriteLine($"E {e0:F6} L_z {l0:F6} Q {q0:F6} 規格化 {n0:F15}");
        Assert.True(q0 > 1 && e0 < 1);
        double rMin = 1e9, rMax = 0, worstE = 0, worstL = 0, worstQ = 0, worstN = 0;
        int peri = 0; double rdPrev = 0;
        var sw = System.Diagnostics.Stopwatch.StartNew();
        while (peri < orbits)
        {
            Assert.True(geo.Step(), "落ちた");
            var s = geo.State;
            var x = new Vec3d(s[1], s[2], s[3]);
            double r = st.R(x); rMin = Math.Min(rMin, r); rMax = Math.Max(rMax, r);
            double rd = x.X * s[5] + x.Y * s[6] + x.Z * s[7];
            if (rdPrev < 0 && rd >= 0) peri++;
            rdPrev = rd;
            if (peri % 50 == 0 || peri == orbits)
            {
                var (e, l, q, nn) = KerrInvariants.Of(st, x, s[4..]);
                worstE = Math.Max(worstE, Math.Abs(e - e0)); worstL = Math.Max(worstL, Math.Abs(l - l0)); worstQ = Math.Max(worstQ, Math.Abs(q - q0) / q0); worstN = Math.Max(worstN, Math.Abs(nn + 1));
            }
        }
        output.WriteLine($"{orbits} 周 ({geo.Integrator.Evaluations} 回の評価、{sw.Elapsed.TotalSeconds:F1} s)、r {rMin:F3}〜{rMax:F3}: E {worstE:E2}、L_z {worstL:E2}、Q (相対) {worstQ:E2}、規格化 {worstN:E2}");
        Assert.True(worstE < 1e-10 && worstL < 1e-10 && worstQ < 1e-10 && worstN < 1e-10);
    }

    /// <summary>DOP853 の確かめ: 調和振動子 y'' = −y の 1000 周期の位相の誤差が刻みの 8 乗で減る (許容誤差を変えて)。</summary>
    [Fact]
    public void Dop853_HarmonicOscillator()
    {
        Span<double> mid = stackalloc double[2];
        foreach (double tol in new[] { 1e-8, 1e-11, 1e-14 })
        {
            var ode = new Dop853(2, (t, y, d) => { d[0] = y[1]; d[1] = -y[0]; }, 0, [1.0, 0.0]) { RelativeTolerance = tol, AbsoluteTolerance = tol };
            ode.Reset(0, [1.0, 0.0]);
            double tEnd = 2000 * Math.PI;
            while (ode.T < tEnd) Assert.True(ode.Step(tEnd));
            double tm = 0.5 * (ode.TOld + ode.T);
            ode.Interpolate(tm, mid);
            output.WriteLine($"許容 {tol:E0}: 誤差 {Math.Abs(ode.Y[0] - 1):E2} ({ode.Evaluations} 回)、密な出力の誤差 {Math.Abs(mid[0] - Math.Cos(tm)):E2}");
            Assert.True(Math.Abs(ode.Y[0] - 1) < 2000 * tol);
            Assert.True(Math.Abs(mid[0] - Math.Cos(tm)) < 2000 * tol);
        }
    }
}
