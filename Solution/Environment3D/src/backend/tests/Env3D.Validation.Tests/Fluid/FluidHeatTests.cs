using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Physics.Fluid;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;
using Env3D.Simulation.Grids;
using Xunit.Abstractions;

namespace Env3D.Validation.Tests.Fluid;

/// <summary>S09-T05: 液体の熱伝導と、剛体との熱のやり取り。</summary>
public sealed class FluidHeatTests(ITestOutputHelper output)
{
    /// <summary>
    /// 無重力で静止した液体の棒 (x 方向に長い) の左半分を T1、右半分を T2 にして、界面の温度分布を
    /// 半無限の接触の解析解 Tm + (T2 − T1)/2 erf(x / (2√(αt))) と比べる (表面から核関数の半径より内側の粒子で)。
    /// </summary>
    private double SlabError(double d, double time)
    {
        double alpha = 1e-4, rho = 1000, c = 4182, k = alpha * rho * c, t1 = 280, t2 = 300;
        var s = new SceneDocument();
        s.Settings.Gravity = Vec3d.Zero;
        s.Settings.BaseDt = 5e-3;
        for (int side = 0; side < 2; side++)
        {
            var e = new EntityDocument { Id = new EntityId(1 + side), Name = side == 0 ? "冷たい" : "熱い", Transform = new Transform(new Vec3d(side == 0 ? -0.06 : 0.06, 0, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
            e.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.06, 0.03, 0.03) });
            e.SetComponent(FluidVolumeComponent.Name, new FluidVolumeComponent
            { Fluid = "custom", Density = rho, Viscosity = 0, SpecificHeat = c, ThermalConductivity = k, Spacing = d, Temperature = side == 0 ? t1 : t2, Display = "particles" });
            s.Entities.Add(e);
        }
        using var h = new SimulationHost([new FluidModule()]);
        var mon = new InvariantMonitor(h, new DiagnosticsHub());
        h.Load(s);
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        var f = (FluidState)h.State!.Modules[FluidModule.ModuleIdValue];
        h.StepFrames((int)Math.Round(time / s.Settings.BaseDt));
        double t = h.State.Time, scale = 2 * Math.Sqrt(alpha * t), sum = 0; int n = 0;
        double inner = 0.03 - 2 * 2 * d;   // 表面から核関数の半径 (2d) の 2 倍より内側
        var x = f.Solver!.X;
        for (int i = 0; i < x.Length; i++)
        {
            if (Math.Abs(x[i].Y) > inner || Math.Abs(x[i].Z) > inner || Math.Abs(x[i].X) > 2 * scale) continue;
            double exact = 0.5 * (t1 + t2) + 0.5 * (t2 - t1) * ParticleStatistics.Erf(x[i].X / scale);
            sum += Math.Abs(f.Temperature[i] - exact); n++;
        }
        mon.Check(h);
        var bal = mon.Tracks.Single(tr => tr.Invariant.Key == "fluid.heatBalance");
        double err = sum / n / (t2 - t1);
        output.WriteLine($"d={d}: t={t:F3}, {n} 粒子, 平均の誤差 {err:E2} (温度差に対して)、熱の収支 {bal.MaxError:E2}");
        Assert.True(bal.MaxError < 1e-12, $"{bal.MaxError}");
        return err;
    }

    /// <summary>熱伝導が解析解と 1% で一致し、間隔を半分にすると誤差が減る。</summary>
    [Fact]
    public void Conduction_MatchesErfSolution()
    {
        double a = SlabError(0.005, 0.5);
        double b = SlabError(0.0025, 0.5);
        Assert.True(a < 0.01, $"{a}");
        Assert.True(b < a, $"{a} {b}");
    }

    /// <summary>
    /// 液体を温度の違う 2 枚の固定の壁 (液体と同じ熱伝導率) ではさむと、定常で温度が直線になり、
    /// 勾配が (T2 − T1) / (壁の間の距離) と一致する (壁との間の熱の抵抗が液体の中と同じに扱われていること)。
    /// </summary>
    [Fact]
    public void SteadyConduction_BetweenWalls_IsLinear()
    {
        double alpha = 1e-3, rho = 1000, c = 4182, k = alpha * rho * c, t1 = 280, t2 = 300, L = 0.06, d = 0.01;
        var s = new SceneDocument();
        s.Settings.Gravity = Vec3d.Zero;
        s.Settings.BaseDt = 5e-3;
        var water = new EntityDocument { Id = new EntityId(1), Name = "液体" };
        water.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.5 * L, 0.06, 0.06) });
        water.SetComponent(FluidVolumeComponent.Name, new FluidVolumeComponent
        { Fluid = "custom", Density = rho, Viscosity = 0, SpecificHeat = c, ThermalConductivity = k, Spacing = d, Temperature = 0.5 * (t1 + t2), Display = "particles" });
        s.Entities.Add(water);
        for (int side = 0; side < 2; side++)
        {
            var w = new EntityDocument { Id = new EntityId(2 + side), Name = "壁", Transform = new Transform(new Vec3d((side == 0 ? -1 : 1) * (0.5 * L + 0.02), 0, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
            w.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.02, 0.1, 0.1) });
            w.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Fixed = true, ThermalConductivity = k, InitialTemperature = side == 0 ? t1 : t2 });
            s.Entities.Add(w);
        }
        using var h = new SimulationHost([new FluidModule()]);
        h.Load(s);
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        var f = (FluidState)h.State!.Modules[FluidModule.ModuleIdValue];
        while (h.State!.Time < 3 * L * L / alpha) h.StepFrames(50);   // 定常へ (最も遅いモードの時定数 L²/(π² α) の 30 倍)
        // 中ほど (側面の自由表面から 2H 以上内側) の粒子で T = a + b x を最小二乗で
        double sx = 0, sy = 0, sxx = 0, sxy = 0; int n = 0;
        var x = f.Solver!.X;
        for (int i = 0; i < x.Length; i++)
        {
            if (Math.Abs(x[i].Y) > 0.02 || Math.Abs(x[i].Z) > 0.02) continue;
            sx += x[i].X; sy += f.Temperature[i]; sxx += x[i].X * x[i].X; sxy += x[i].X * f.Temperature[i]; n++;
        }
        double slope = (n * sxy - sx * sy) / (n * sxx - sx * sx), exact = (t2 - t1) / L;
        output.WriteLine($"t={h.State.Time:F2}: 勾配 {slope:F3} K/m (解析 {exact:F3})、{n} 粒子, 位置の範囲 {x.Min(p => p.X):F4}..{x.Max(p => p.X):F4}");
        Assert.True(Math.Abs(slope / exact - 1) < 0.03, $"{slope} {exact}");
    }

    /// <summary>
    /// 熱い箱を水に浮かべると、箱は冷え水は温まり (平衡へ近づく)、液体・箱・壁 (熱の溜め) の熱の和が保たれる。
    /// 熱の受け渡しは 1 ステップ遅れなので、液体が渡してまだ箱が受け取っていない分を足す。
    /// </summary>
    [Fact]
    public void HotBox_InWater_CoolsAndConservesHeat()
    {
        var scene = FluidCouplingTests.Tank(0.1, 0.06, 0.03, 500, 0.01, gap: -0.02);   // 初めから水に沈めておく
        var box = scene.Entities.Single(e => e.Id == new EntityId(100));
        box.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Density = 500, Restitution = 0, SpecificHeat = 20, ThermalConductivity = 50, InitialTemperature = 353.15 });
        using var h = new SimulationHost([new BodiesModule(), new FluidModule()]);
        var mon = new InvariantMonitor(h, new DiagnosticsHub());
        h.Load(scene);
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        var f = (FluidState)h.State!.Modules[FluidModule.ModuleIdValue];
        var b = (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue];
        int i = Array.IndexOf(b.Ids, new EntityId(100));
        double Total() => f.ThermalEnergy() + f.HeatOut + b.Thermal.Energy() + b.Thermal.HeatOut + (f.HeatSent - b.Thermal.HeatIn);
        double e0 = Total(), tb0 = b.Thermal.RigidT[i], tw0 = f.Temperature.Average();
        double prev = tb0;
        for (int k = 0; k < 5; k++)
        {
            h.StepFrames(50);
            Assert.NotEqual(SimStatus.Faulted, h.Status);
            double tb = b.Thermal.RigidT[i];
            output.WriteLine($"t={h.State.Time:F2} box {tb:F3} K, water max {f.Temperature.Max():F3} mean {f.Temperature.Average():F5}, heat {(Total() - e0) / e0:E2}, walls {f.HeatOut:F3} J");
            Assert.True(tb < prev, "箱が冷えていない");
            prev = tb;
        }
        mon.Check(h);
        Assert.True(Math.Abs(Total() - e0) / e0 < 1e-12, $"{(Total() - e0) / e0:E2}");
        Assert.True(mon.Tracks.Single(t => t.Invariant.Key == "fluid.heatBalance").MaxError < 1e-12);
        Assert.True(mon.Tracks.Single(t => t.Invariant.Key == "stat.energyBalance").MaxError < 1e-12);
        Assert.True(f.Temperature.Average() > tw0, "水が温まっていない");
        Assert.True(f.Temperature.Max() < prev, "箱より熱い水がある");
    }
}
