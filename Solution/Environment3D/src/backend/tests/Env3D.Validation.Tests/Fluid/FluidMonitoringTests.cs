using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Fluid;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;
using Env3D.Simulation.Modules;
using Xunit.Abstractions;

namespace Env3D.Validation.Tests.Fluid;

/// <summary>S09-T08: 流体の監視量 (V09-8) と精密再計算への対応。</summary>
public sealed class FluidMonitoringTests(ITestOutputHelper output)
{
    private (InvariantTrack Mass, InvariantTrack Energy, InvariantTrack? Momentum, InvariantTrack? Density) Run(SceneDocument scene, double time, string name)
    {
        using var h = new SimulationHost([new FluidModule()]);
        var mon = new InvariantMonitor(h, new DiagnosticsHub());
        h.Load(scene);
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        while (h.State!.Time < time) { h.StepFrames(10); mon.Check(h); }
        InvariantTrack T(string k) => mon.Tracks.Single(t => t.Invariant.Key == k);
        var r = (T("fluid.mass"), T("fluid.energyBalance"), mon.Tracks.SingleOrDefault(t => t.Invariant.Key == "fluid.momentum"), mon.Tracks.SingleOrDefault(t => t.Invariant.Key == "fluid.densityError"));
        output.WriteLine($"{name}: t={h.State.Time:F3}, 質量 {r.Item1.MaxError:E1}, エネルギー収支 {r.Item2.MaxError:E2}, 運動量 {(r.Item3 is { Applicable: true } m ? m.MaxError.ToString("E2") : "対象外")}, 密度 {(r.Item4 is { } d ? (d.LastValue).ToString("P3") : "-")}");
        return r;
    }

    private static SceneDocument Water()
    {
        var s = new SceneDocument();
        s.Settings.Gravity = new Vec3d(0, -9.81, 0);
        s.Settings.BaseDt = 2e-3;
        var floor = new EntityDocument { Id = new EntityId(1), Name = "床" };
        floor.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "plane" });
        s.Entities.Add(floor);
        var water = new EntityDocument { Id = new EntityId(2), Name = "水", Transform = new Transform(new Vec3d(0, 0.1, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        water.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.05, 0.05, 0.05) });
        water.SetComponent(FluidVolumeComponent.Name, new FluidVolumeComponent { Spacing = 0.01 });
        s.Entities.Add(water);
        return s;
    }

    /// <summary>V09-8: 床に崩れる水、真空へ広がる気体の球 (外力なし)、降着円盤で、エネルギー収支 &lt; 1e-3、質量の誤差 0。</summary>
    [Fact]
    public void V09_8_Balances()
    {
        var w = Run(Water(), 0.3, "水");
        Assert.Equal(0, w.Mass.MaxError);
        Assert.True(w.Energy.MaxError < 1e-3, $"{w.Energy.MaxError}");
        Assert.False(w.Momentum!.Applicable);   // 床と重力がある
        Assert.True(w.Density!.LastValue < 0.01, $"{w.Density.LastValue}");

        var gas = new SceneDocument();
        gas.Settings.Gravity = Vec3d.Zero;
        var ball = new EntityDocument { Id = new EntityId(1), Name = "気体", Transform = new Transform(Vec3d.Zero, Quatd.Identity, new Vec3d(1, 1, 1)) };
        ball.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 0.05 });
        ball.SetComponent(FluidVolumeComponent.Name, new FluidVolumeComponent { Fluid = "gas", Spacing = 0.01, Density = 1, Pressure = 100, Velocity = new Vec3d(1, 0, 0) });
        gas.Entities.Add(ball);
        var g = Run(gas, 0.01, "気体");
        Assert.Equal(0, g.Mass.MaxError);
        Assert.True(g.Energy.MaxError < 1e-3, $"{g.Energy.MaxError}");
        Assert.True(g.Momentum!.Applicable);
        Assert.True(g.Momentum.MaxError < 1e-12, $"{g.Momentum.MaxError}");

        var d = Run(AccretionDiskTests.Disk(0.05, 0.1, cs: 0.1), 1.0, "円盤");
        Assert.True(d.Mass.MaxError < 1e-15, $"{d.Mass.MaxError}");
        Assert.True(d.Energy.MaxError < 1e-3, $"{d.Energy.MaxError}");
    }

    /// <summary>精密再計算: 刻みを細かくしたモジュールと、空間の倍率 2 で粒子の間隔が半分のシーン。</summary>
    [Fact]
    public void Refinement_HalvesSpacingAndStep()
    {
        var m = new FluidModule();
        var s = Water();
        m.RefineScene(s, new Refinement(2, 2));
        Assert.Equal(0.005, s.Entities[1].GetComponent<FluidVolumeComponent>(FluidVolumeComponent.Name)!.Spacing, 12);
        var fine = Assert.IsType<FluidModule>(((IRefinable)m).Refined(new Refinement(4)));
        var st = (FluidState)m.Compile(Water(), new ModuleContext(Water(), null));
        st.Solver!.V[0] = new Vec3d(1, 0, 0);
        double coarse = m.CreateStepper(new ModuleContext(Water(), null)).MaxStableDt(st);
        double f4 = fine.CreateStepper(new ModuleContext(Water(), null)).MaxStableDt(st);
        Assert.Equal(coarse / 4, f4, 12);
    }
}
