using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Fluid;
using Env3D.Physics.Fluid.Sph;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;
using Xunit.Abstractions;

namespace Env3D.Validation.Tests.Fluid;

/// <summary>気体の自己重力 (円盤・ガス雲)。</summary>
public sealed class GasSelfGravityTests(ITestOutputHelper output)
{
    /// <summary>
    /// ポリトロープ n = 1 (γ = 2) の星 (G = M = R = 1) の静水圧平衡: ρ = ρc sin(x)/x (x = π r / R)、ρc = π/4、p = K ρ²、K = 2/π。
    /// 一様な格子の球を、質量の分布 M(r) = (sin x − x cos x)/π に合わせて半径の向きに伸ばして置き、等エントロピー (p = K ρ²) のまま速度を減衰させて
    /// 粒子の並びをなじませる (表面の 1 層は SPH の密度が欠けて釣り合わないので)。なじんだ後の密度の分布が解析の平衡と一致し、
    /// その後に減衰なしで力学的な時間 √(R³/GM) = 1 の 3 倍動かしても中心の密度と半径が保たれ、エネルギーと運動量が保たれる。
    /// </summary>
    [Fact]
    public void Polytrope_n1_HydrostaticEquilibrium()
    {
        double d = 0.1, h = 2 * d, k = 2 / Math.PI;
        static double Frac(double r) { double x = Math.PI * r; return (Math.Sin(x) - x * Math.Cos(x)) / Math.PI; }
        static double Rho(double r) { double x = Math.PI * r; return x < 1e-9 ? Math.PI / 4 : Math.PI / 4 * Math.Sin(x) / x; }
        static double Inverse(double f) { double lo = 0, hi = 1; for (int it = 0; it < 60; it++) { double mid = 0.5 * (lo + hi); if (Frac(mid) < f) lo = mid; else hi = mid; } return 0.5 * (lo + hi); }
        var x0 = new List<Vec3d>();
        int m = (int)Math.Ceiling(1 / d);
        for (int i = -m; i <= m; i++) for (int j = -m; j <= m; j++) for (int l = -m; l <= m; l++)
        {
            var p = new Vec3d(i * d, j * d, l * d);
            if (p.Length < 1) x0.Add(p);
        }
        int n = x0.Count;
        var xs = x0.Select(p => p.Length == 0 ? p : p * (Inverse(Math.Pow(p.Length, 3)) / p.Length)).ToArray();
        var s = CompressibleSphSolver.Create(xs, Enumerable.Repeat(1.0 / n, n).ToArray(), new double[n], 2, Vec3d.Zero, initialH: 3.2 * d);
        s.SelfG = 1; s.SelfSoftening = h;
        void Isentropic() { for (int i = 0; i < n; i++) s.U[i] = k * s.Rho[i]; s.Refresh(); }
        Isentropic();
        // なじませる: 2 単位時間、毎ステップ速度を減衰 (時定数 0.1)
        while (s.Time < 2)
        {
            double dt = s.MaxStableDt();
            s.Step(dt);
            double f = Math.Exp(-dt / 0.1);
            for (int i = 0; i < n; i++) s.V[i] *= f;
            Isentropic();
        }
        double HalfMassRadius() { var r = s.X.Select(p => p.Length).OrderBy(v => v).ToArray(); return r[n / 2]; }
        double CentralRho() => Enumerable.Range(0, n).Where(i => s.X[i].Length < 0.2).Average(i => s.Rho[i]);
        double rExact = Inverse(0.5);
        // 解析の中心の密度 (半径 0.2 の球の体積平均)
        double rhoCEx = 0; for (int q = 0; q < 200; q++) { double r = (q + 0.5) / 200 * 0.2; rhoCEx += 3 * r * r * (0.2 / 200) / 0.008 * Rho(r); }
        double worstProfile = 0;
        for (int q = 0; q < 8; q++)
        {
            var idx = Enumerable.Range(0, n).Where(i => s.X[i].Length >= q * 0.1 && s.X[i].Length < (q + 1) * 0.1).ToArray();
            double rho = idx.Average(i => s.Rho[i]), ex = idx.Average(i => Rho(s.X[i].Length));
            worstProfile = Math.Max(worstProfile, Math.Abs(rho / ex - 1));
            output.WriteLine($"r {q * 0.1:F1}-{(q + 1) * 0.1:F1}: 密度 {rho:F4} (解析 {ex:F4}、{rho / ex - 1:P2})");
        }
        double rh0 = HalfMassRadius(), rc0 = CentralRho();
        output.WriteLine($"{n} 粒子、h = {h}: なじんだ後 r_half {rh0:F4} (解析 {rExact:F4})、中心の密度 {rc0:F4} (解析 {rhoCEx:F4})");
        for (int i = 0; i < n; i++) s.V[i] = Vec3d.Zero;
        s.Refresh();
        double E() => s.KineticEnergy() + s.InternalEnergy() + s.SelfPotential();
        double e0 = E(), t0 = s.Time, worstR = 0, worstC = 0;
        while (s.Time < t0 + 3)
        {
            s.Step(Math.Min(s.MaxStableDt(), t0 + 3 - s.Time));
            worstR = Math.Max(worstR, Math.Abs(HalfMassRadius() / rh0 - 1));
            worstC = Math.Max(worstC, Math.Abs(CentralRho() / rc0 - 1));
        }
        var mom = Vec3d.Zero; for (int i = 0; i < n; i++) mom += s.M[i] * s.V[i];
        double de = Math.Abs(E() - e0) / Math.Abs(e0);
        output.WriteLine($"減衰なしで 3: r_half の最大の変化 {worstR:P2}、中心の密度の最大の変化 {worstC:P2}、エネルギー {de:E2}、運動量 {mom.Length:E2}");
        Assert.True(worstProfile < 0.05, $"密度の分布 {worstProfile:P2}");
        Assert.True(Math.Abs(rh0 / rExact - 1) < 0.02, $"r_half {rh0} / {rExact}");
        Assert.True(worstR < 0.02 && worstC < 0.03, $"平衡の保持 {worstR:P2} {worstC:P2}");
        Assert.True(de < 1e-3, $"エネルギー {de:E2}");
        Assert.True(mom.Length < 1e-12, $"運動量 {mom.Length:E2}");
    }

    /// <summary>G = 1、質量 1、半径 1 の一様な冷たいガス球 (熱のエネルギーは重力の 1e-3)。selfGravity を有効にした気体。</summary>
    internal static SceneDocument ColdSphere(double d)
    {
        var s = new SceneDocument();
        s.Settings.Gravity = Vec3d.Zero;
        s.Settings.MutualGravity = true;
        s.Settings.GravitationalConstant = 1;
        s.Settings.BaseDt = 0.02;
        var gas = new EntityDocument { Id = new EntityId(1), Name = "ガス雲" };
        gas.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 1 });
        gas.SetComponent(FluidVolumeComponent.Name, new FluidVolumeComponent { Fluid = "gas", Density = 3 / (4 * Math.PI), Pressure = 1e-4, Gamma = 5.0 / 3, Spacing = d, SelfGravity = true });
        s.Entities.Add(gas);
        return s;
    }

    /// <summary>
    /// 圧力のない一様な球の自由落下: どの殻も r/R = cos²β、t = √(R³/(2GM)) (β + sin β cos β) で同じ割合で縮む (自由落下の時間 t_ff = 1.11)。
    /// シーンから作った冷たいガス球 (間隔 0.08、7,153 粒子) の質量の重みの 2 乗平均の半径の比が、t = 0.8 (0.72 t_ff、r/R = 0.63) で解析と 2.5% で一致し、
    /// エネルギーの収支と運動量が保たれる。差は人工粘性 (一様に縮む流れも衝撃波と区別できず、収縮を遅らせる) によるもので、間隔に比例して減る
    /// (間隔 0.125 で 3.4%、0.08 で 1.6%、人工粘性なしなら 0.125 で 0.8%)。
    /// </summary>
    [Fact]
    public void ColdUniformSphere_FreeFallCollapse()
    {
        using var h = new SimulationHost([new FluidModule()]);
        var mon = new InvariantMonitor(h, new DiagnosticsHub());
        h.Load(ColdSphere(0.08));
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        var f = (FluidState)h.State!.Modules[FluidModule.ModuleIdValue];
        var g = f.Gas!;
        Assert.True(g.SelfG == 1 && g.SelfSoftening > 0);
        double Rms() { double a = 0, m = 0; for (int i = 0; i < g.Count; i++) { a += g.M[i] * g.X[i].LengthSquared; m += g.M[i]; } return Math.Sqrt(a / m); }
        double r0 = Rms(), tEnd = 0.8;
        while (h.State!.Time < tEnd - 1e-9) { h.StepFrames(1); Assert.NotEqual(SimStatus.Faulted, h.Status); }
        double t = h.State.Time, lo = 0, hi = Math.PI / 2;
        for (int it = 0; it < 60; it++) { double b = 0.5 * (lo + hi); if (Math.Sqrt(0.5) * (b + Math.Sin(b) * Math.Cos(b)) < t) lo = b; else hi = b; }
        double exact = Math.Pow(Math.Cos(0.5 * (lo + hi)), 2), ratio = Rms() / r0;
        mon.Check(h);
        var bal = mon.Tracks.Single(tr => tr.Invariant.Key == "fluid.energyBalance");
        var mom = Vec3d.Zero; for (int i = 0; i < g.Count; i++) mom += g.M[i] * g.V[i];
        output.WriteLine($"{g.Count} 粒子、t = {t:F3}: 半径の比 {ratio:F4} (解析 {exact:F4}、{ratio / exact - 1:P2})、収支 {bal.MaxError:E2}、運動量 {mom.Length:E2}");
        Assert.True(Math.Abs(ratio / exact - 1) < 0.025, $"{ratio} / {exact}");
        Assert.True(bal.MaxError < 1e-3, $"収支 {bal.MaxError:E2}");
        Assert.True(mom.Length < 1e-12, $"運動量 {mom.Length:E2}");
    }

    [Fact]
    public void SelfGravitySnapshot_RestoresAndContinuesIdentically()
    {
        using var a = new SimulationHost([new FluidModule()]);
        a.Load(ColdSphere(0.2));
        a.StepFrames(3);
        using var ms = new MemoryStream();
        Env3D.Simulation.Persistence.Snapshot.Save(a, ms);
        a.StepFrames(3);
        var fa = (FluidState)a.State!.Modules[FluidModule.ModuleIdValue];
        using var b = new SimulationHost([new FluidModule()]);
        ms.Position = 0;
        Env3D.Simulation.Persistence.Snapshot.Load(b, ms);
        b.StepFrames(3);
        var fb = (FluidState)b.State!.Modules[FluidModule.ModuleIdValue];
        Assert.Equal(fa.Gas!.X, fb.Gas!.X);
        Assert.Equal(fa.Gas.U, fb.Gas.U);
    }

    /// <summary>dT/dt = −a (T⁴ − Te⁴) の厳密な解 (Te = 0 なら T0 (1 + 3 a T0³ t)^(−1/3)、それ以外は陰の式 G(T) = G(T0) − a t を二分法で解く)。</summary>
    internal static double CoolingExact(double t0, double te, double a, double t)
    {
        if (te == 0) return t0 * Math.Pow(1 + 3 * a * t0 * t0 * t0 * t, -1.0 / 3);
        double G(double x) => (Math.Log(Math.Abs((x - te) / (x + te))) - 2 * Math.Atan(x / te)) / (4 * te * te * te);
        double target = G(t0) - a * t, lo = Math.Min(t0, te), hi = Math.Max(t0, te);
        for (int it = 0; it < 200; it++)
        {
            double mid = 0.5 * (lo + hi);
            // G(T(t)) = G(T0) − a t。T > Te では G は T とともに増え、T < Te では減る
            bool tooHigh = t0 > te ? G(mid) > target : G(mid) < target;
            if (tooHigh) hi = mid; else lo = mid;
        }
        return 0.5 * (lo + hi);
    }

    /// <summary>
    /// 光学的に薄い放射冷却: 静止した一様な気体 (周期の箱) の温度が dT/dt = −(4 κ σ / c_v)(T⁴ − T_env⁴) の厳密な解と一致し (温度の変化の 2e-4、測定 3e-5〜8e-5)、
    /// 内部エネルギーの減り方が放射した熱と一致する。周りが 0 K (冷える) と、周りのほうが熱い (温まる) 場合。
    /// </summary>
    [Theory]
    [InlineData(1000.0, 0.0)]
    [InlineData(1000.0, 600.0)]
    [InlineData(300.0, 800.0)]
    public void OpticallyThinCooling_MatchesExactSolution(double t0, double te)
    {
        double d = 0.1, rho = 1e-9, gamma = 5.0 / 3, molar = 0.002, cv = FluidState.GasConstant / ((gamma - 1) * molar), kappa = 1e5;   // 冷える時間 (~1e-4 s) を音が粒子の間を渡る時間より長く
        int nx = 6;
        var x = new List<Vec3d>();
        for (int k = 0; k < nx; k++) for (int j = 0; j < nx; j++) for (int i = 0; i < nx; i++) x.Add(new Vec3d((i + 0.5) * d, (j + 0.5) * d, (k + 0.5) * d));
        int n = x.Count;
        var s = CompressibleSphSolver.Create([.. x], Enumerable.Repeat(rho * d * d * d, n).ToArray(), Enumerable.Repeat(cv * t0, n).ToArray(), gamma, Vec3d.Zero,
            periodic: new PeriodicBox(Vec3d.Zero, new Vec3d(nx * d, nx * d, nx * d), true, true, true), initialH: 3.2 * d);
        s.Opacity = Enumerable.Repeat(kappa, n).ToArray(); s.SpecificHeatV = Enumerable.Repeat(cv, n).ToArray(); s.EnvironmentTemperature = te;
        double a = 4 * kappa * CompressibleSphSolver.StefanBoltzmann / cv;
        // 温度の差が e 分の 1 ほどになるまで (緩和の時間 1 / (4 a T³) の数倍)
        double tEnd = 2 / (4 * a * Math.Pow(Math.Max(t0, te), 3));
        double e0 = s.InternalEnergy();
        int steps = 0;
        while (s.Time < tEnd) { s.Step(Math.Min(s.MaxStableDt(), tEnd - s.Time)); steps++; }
        double tNum = s.U.Average() / cv, exact = CoolingExact(t0, te, a, s.Time);
        double err = Math.Abs(tNum - exact) / Math.Abs(t0 - exact), bal = Math.Abs(s.InternalEnergy() + s.Radiated - e0) / Math.Abs(s.Radiated);
        output.WriteLine($"T0 {t0} K、Te {te} K: t = {s.Time:E3} s ({steps} ステップ) で T {tNum:F3} K (厳密 {exact:F3}、変化に対して {err:E2})、収支 {bal:E2}、速度 {s.V.Max(v => v.Length):E1}");
        Assert.True(err < 2e-4, $"{err:E2}");
        Assert.True(bal < 1e-10, $"{bal:E2}");
    }

    /// <summary>シーンの気体 (不透明度あり) の放射冷却: エネルギーの収支 (放射した熱を含む) が保たれ、近似が登録され、スナップショットから同じに続く。</summary>
    [Fact]
    public void RadiatingGas_EnergyBalanceAndSnapshot()
    {
        SceneDocument Scene()
        {
            var s = ColdSphere(0.2);
            var fv = s.Entities[0].GetComponent<FluidVolumeComponent>(FluidVolumeComponent.Name)!;
            fv.Pressure = 0.05; fv.Opacity = 0.05; fv.MolarMass = 2000; fv.SelfGravity = true;   // G = 1 の単位で T ≈ 50 K
            s.Entities[0].SetComponent(FluidVolumeComponent.Name, fv);
            return s;
        }
        using var a = new SimulationHost([new FluidModule()]);
        var mon = new InvariantMonitor(a, new DiagnosticsHub());
        a.Load(Scene());
        var fa = (FluidState)a.State!.Modules[FluidModule.ModuleIdValue];
        Assert.NotNull(fa.Gas!.Opacity);
        double u0 = fa.Gas.InternalEnergy();
        a.StepFrames(10);
        using var ms = new MemoryStream();
        Env3D.Simulation.Persistence.Snapshot.Save(a, ms);
        a.StepFrames(10);
        mon.Check(a);
        var bal = mon.Tracks.Single(tr => tr.Invariant.Key == "fluid.energyBalance");
        output.WriteLine($"放射した熱 {fa.Gas.Radiated:E3} (初めの内部エネルギー {u0:E3})、光学的厚さ {fa.GasOpticalDepth():E2}、収支 {bal.MaxError:E2}");
        Assert.True(fa.Gas.Radiated > 0.01 * u0, "冷えていない");
        Assert.True(bal.MaxError < 1e-3, $"収支 {bal.MaxError:E2}");
        var approx = new FluidModule().Approximations.Single(x => x.Key == "fluid.opticallyThinCooling");
        Assert.True(approx.InUse!(fa));
        Assert.True(approx.Check!(fa).InRange == (fa.GasOpticalDepth() < 1));
        using var b = new SimulationHost([new FluidModule()]);
        ms.Position = 0;
        Env3D.Simulation.Persistence.Snapshot.Load(b, ms);
        b.StepFrames(10);
        var fb = (FluidState)b.State!.Modules[FluidModule.ModuleIdValue];
        Assert.Equal(fa.Gas.X, fb.Gas!.X);
        Assert.Equal(fa.Gas.U, fb.Gas.U);
        Assert.Equal(fa.Gas.Radiated, fb.Gas.Radiated);
    }
}
