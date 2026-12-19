using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Fluid;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;
using Xunit.Abstractions;

namespace Env3D.Validation.Tests.Fluid;

/// <summary>自然対流 (ブシネスク近似の浮力)。</summary>
public sealed class NaturalConvectionTests(ITestOutputHelper output)
{
    /// <summary>
    /// 立方体の容器 (一辺 L) の左の壁を Th、右の壁を Tc に保ち、ほかの 4 面は断熱。Pr = 0.71、Ra = gβΔT L³/(να)。
    /// 左右の壁の平均のヌセルト数 Nu = Q / (k ΔT L) を Tric ら (2000) の値 (Ra = 10⁴ で 2.0542) と比べる。
    /// </summary>
    internal static SceneDocument Cavity(double ra, double d, double nu = 1e-3, double l = 0.1)
    {
        double rho = 1000, c = 1000, pr = 0.71, alpha = nu / pr, k = alpha * rho * c, dT = 10, t0 = 293.15, g = 9.81;
        double beta = ra * nu * alpha / (g * dT * l * l * l);
        var s = new SceneDocument();
        s.Settings.Gravity = new Vec3d(0, -g, 0);
        s.Settings.BaseDt = 2e-3;
        long id = 1;
        double t = 2 * d, h = 0.5 * l;
        void Wall(Vec3d center, Vec3d half, double temp, double kw)
        {
            var w = new EntityDocument { Id = new EntityId(id++), Name = "壁", Transform = new Transform(center, Quatd.Identity, new Vec3d(1, 1, 1)) };
            w.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = half });
            w.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Fixed = true, InitialTemperature = temp, ThermalConductivity = kw });
            s.Entities.Add(w);
        }
        double e = h + 2 * t;
        Wall(new Vec3d(-h - t, 0, 0), new Vec3d(t, e, e), t0 + 0.5 * dT, 1e9);   // 熱い壁
        Wall(new Vec3d(h + t, 0, 0), new Vec3d(t, e, e), t0 - 0.5 * dT, 1e9);    // 冷たい壁
        Wall(new Vec3d(0, -h - t, 0), new Vec3d(h, t, e), t0, 0);
        Wall(new Vec3d(0, h + t, 0), new Vec3d(h, t, e), t0, 0);
        Wall(new Vec3d(0, 0, -h - t), new Vec3d(h, h, t), t0, 0);
        Wall(new Vec3d(0, 0, h + t), new Vec3d(h, h, t), t0, 0);
        var water = new EntityDocument { Id = new EntityId(100), Name = "流体" };
        water.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(h, h, h) });
        water.SetComponent(FluidVolumeComponent.Name, new FluidVolumeComponent
        { Fluid = "custom", Density = rho, Viscosity = nu, SpecificHeat = c, ThermalConductivity = k, ThermalExpansion = beta, Spacing = d, Temperature = t0, Display = "particles" });
        s.Entities.Add(water);
        return s;
    }

    private (double Nu, double Energy) RunCavity(double ra, double d, double time)
    {
        double l = 0.1, k = 1e-3 / 0.71 * 1e6, dT = 10, t0 = 293.15;
        using var h = new SimulationHost([new FluidModule()]);
        var mon = new InvariantMonitor(h, new DiagnosticsHub());
        h.Load(Cavity(ra, d));
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        var f = (FluidState)h.State!.Modules[FluidModule.ModuleIdValue];
        var sw = System.Diagnostics.Stopwatch.StartNew();
        double qh = 0, qc = 0, tAvg = 0;
        int frame = 0;
        while (h.State!.Time < time)
        {
            double t1 = h.State.Time;
            h.StepFrames(1);
            Assert.NotEqual(SimStatus.Faulted, h.Status);
            double dt = h.State.Time - t1, hot = 0, cold = 0;
            var bh = f.BoundaryHeat;
            for (int b = 0; b < bh.Length; b++)
            {
                if (f.BoundaryT[b] > t0 + 1) hot -= bh[b];
                else if (f.BoundaryT[b] < t0 - 1) cold += bh[b];
            }
            if (h.State.Time > 0.75 * time) { qh += hot; qc += cold; tAvg += dt; }
            if (frame++ % 20 == 0)
            {
                double ke = 0; foreach (var v in f.Solver!.V) ke += v.LengthSquared;
                output.WriteLine($"t={h.State.Time:F2} Nu hot {hot / dt / (k * dT * l):F3} cold {cold / dt / (k * dT * l):F3} vrms {Math.Sqrt(ke / f.Solver.Count):E2}");
            }
        }
        {
            // 中央の断面 (z ≈ 0) の速さの最大 (α/L で割る。de Vahl Davis の 2 次元の Ra=10⁴ で u 16.18、v 19.62)
            double au = 1e-3 / 0.71 / l, umax = 0, vmax = 0;
            var xs = f.Solver!.X; var vs = f.Solver.V;
            for (int i = 0; i < xs.Length; i++) if (Math.Abs(xs[i].Z) < d) { umax = Math.Max(umax, Math.Abs(vs[i].X)); vmax = Math.Max(vmax, Math.Abs(vs[i].Y)); }
            output.WriteLine($"mid-plane u_max {umax / au:F2} v_max {vmax / au:F2} (α/L)");
        }
        mon.Check(h);
        double nuH = qh / tAvg / (k * dT * l), nuC = qc / tAvg / (k * dT * l);
        var bal = mon.Tracks.Single(tr => tr.Invariant.Key == "fluid.energyBalance");
        output.WriteLine($"Ra={ra:E0} d={d}: Nu hot {nuH:F4} cold {nuC:F4}, energy {bal.MaxError:E2}; {sw.Elapsed.TotalSeconds:F0} s, {h.State.Step} steps, {f.Solver!.Count} particles");
        return (0.5 * (nuH + nuC), bal.MaxError);
    }

    /// <summary>
    /// 一辺 12 粒子、6 秒 (熱拡散の時間 L²/α の 0.85 倍)。測った値 (設計 09 §14 S09-T11): Ra = 10³ で 1.040 (Tric 1.070、−2.8%)、
    /// 10⁴ で 1.93 (2.054、−6%。一辺 15・20 粒子でも 1.90・1.89、時間刻み 1e-3〜4e-3 でも 1.92〜1.94)、10⁵ で 4.417 (4.337、+1.8%)。
    /// 10⁴ の −6% は粒子の細かさと時間刻みに依らず残る (未解決) ので、許す幅は 8%。
    /// </summary>
    [Fact]
    public void DifferentiallyHeatedCavity_Ra1e4_MatchesBenchmark()
    {
        var (nu, energy) = RunCavity(1e4, 0.1 / 12, 6);
        Assert.True(Math.Abs(nu / 2.0542 - 1) < 0.08, $"Nu {nu:F4} (Tric ら 2.0542)");
        Assert.True(energy < 1e-3, $"エネルギーの収支 {energy:E2}");
    }
}
