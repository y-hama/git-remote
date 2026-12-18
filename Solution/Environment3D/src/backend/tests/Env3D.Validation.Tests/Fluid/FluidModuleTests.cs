using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Fluid;
using Env3D.Simulation.Control;

namespace Env3D.Validation.Tests.Fluid;

/// <summary>S09-T02: 液体のモジュール (FluidVolume をシーンから読み、固定物・平面を境界にする)。</summary>
public sealed class FluidModuleTests
{
    private static SceneDocument WaterOnFloor()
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

    [Fact]
    public void WaterBlock_SpreadsOnFloor_WithoutLeaking()
    {
        using var h = new SimulationHost([new FluidModule()]);
        h.Load(WaterOnFloor());
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        var f = (FluidState)h.State!.Modules[FluidModule.ModuleIdValue];
        Assert.Equal(1000, f.Solver!.Count);
        double h0 = f.Solver.X.Max(x => x.Y);
        h.StepFrames(150);   // 0.3 s
        var x = f.Solver.X;
        Assert.All(x, p => Assert.True(double.IsFinite(p.X) && p.Y > -0.005, $"{p}"));
        Assert.True(x.Max(p => p.Y) < h0 - 0.02, "崩れていない");
        Assert.True(x.Max(p => Math.Abs(p.X)) > 0.08, "広がっていない");
        // 既定の表示は表面 (S09-T06): 粒子は出さず、表面のメッシュを出す
        int n = 0; f.ReadParticles((id, pos, r) => n += pos.Length);
        Assert.Equal(0, n);
        int tris = 0; f.ReadSurfaces((id, v, idx) => { Assert.Equal(new EntityId(2), id); tris += idx.Length / 3; });
        Assert.True(tris > 100);
    }

    [Fact]
    public void Snapshot_RestoresAndContinuesIdentically()
    {
        using var a = new SimulationHost([new FluidModule()]);
        a.Load(WaterOnFloor());
        a.StepFrames(20);
        using var ms = new MemoryStream();
        Env3D.Simulation.Persistence.Snapshot.Save(a, ms);
        a.StepFrames(10);
        var fa = (FluidState)a.State!.Modules[FluidModule.ModuleIdValue];
        using var b = new SimulationHost([new FluidModule()]);
        ms.Position = 0;
        Env3D.Simulation.Persistence.Snapshot.Load(b, ms);
        b.StepFrames(10);
        var fb = (FluidState)b.State!.Modules[FluidModule.ModuleIdValue];
        Assert.Equal(fa.Solver!.X, fb.Solver!.X);
    }

    [Fact]
    public void MixedFluids_AreRejected()
    {
        var s = WaterOnFloor();
        var oil = new EntityDocument { Id = new EntityId(3), Name = "油", Transform = new Transform(new Vec3d(0.3, 0.1, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        oil.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.02, 0.02, 0.02) });
        oil.SetComponent(FluidVolumeComponent.Name, new FluidVolumeComponent { Fluid = "oil", Spacing = 0.01 });
        s.Entities.Add(oil);
        Assert.Throws<InvalidOperationException>(() => FluidState.Build(s));
    }

    /// <summary>S09-T04: 床の上の気体の塊 (理想気体、音速 約 12 m/s)。</summary>
    private static SceneDocument GasOnFloor()
    {
        var s = WaterOnFloor();
        s.Entities.RemoveAll(e => e.Name == "水");
        var gas = new EntityDocument { Id = new EntityId(4), Name = "気体", Transform = new Transform(new Vec3d(0, 0.06, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        gas.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.05, 0.05, 0.05) });
        gas.SetComponent(FluidVolumeComponent.Name, new FluidVolumeComponent { Fluid = "gas", Spacing = 0.01, Density = 1, Pressure = 100, Gamma = 1.4 });
        s.Entities.Add(gas);
        return s;
    }

    [Fact]
    public void GasBlock_ExpandsAboveFloor_ConservingEnergy()
    {
        using var h = new SimulationHost([new FluidModule()]);
        var scene = GasOnFloor();
        scene.Settings.Gravity = Vec3d.Zero;
        h.Load(scene);
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        var f = (FluidState)h.State!.Modules[FluidModule.ModuleIdValue];
        var g = f.Gas!;
        Assert.Null(f.Solver);
        Assert.Equal(1000, g.Count);
        Assert.Equal(1.0, g.Rho[g.Count / 2 + 55], 0.02);   // 塊の中ほど
        double e0 = g.KineticEnergy() + g.InternalEnergy(), w0 = g.X.Max(x => Math.Abs(x.X));
        while (h.State!.Time < 0.02) h.StepFrames(10);   // 音が 0.24 m 進む (1 ステップは CFL で約 0.2 ms)
        Assert.All(g.X, p => Assert.True(double.IsFinite(p.X) && p.Y > -1e-9, $"{p}"));
        Assert.True(g.X.Max(x => Math.Abs(x.X)) > w0 + 0.03, "広がっていない");
        Assert.True(g.KineticEnergy() > 0.05 * e0, "内部エネルギーが運動に変わっていない");
        // 床は動かないので仕事をしない: 全エネルギー (運動 + 内部) が保たれる。残る誤差は真空へ一気に広がる最初の数ステップの時間積分の誤差 (約 5e-4)
        Assert.True(Math.Abs((g.KineticEnergy() + g.InternalEnergy()) / e0 - 1) < 2e-3, $"{(g.KineticEnergy() + g.InternalEnergy()) / e0 - 1:E2}");
        int n = 0; f.ReadParticles((id, pos, r) => { Assert.Equal(new EntityId(4), id); n += pos.Length; });
        Assert.Equal(1000, n);
        f.ReadParticleQuantity("fluid.temperature", (id, t) => Assert.All(t, x => Assert.True(x > 0 && double.IsFinite(x))));
    }

    [Fact]
    public void GasSnapshot_RestoresAndContinuesIdentically()
    {
        using var a = new SimulationHost([new FluidModule()]);
        a.Load(GasOnFloor());
        a.StepFrames(3);
        using var ms = new MemoryStream();
        Env3D.Simulation.Persistence.Snapshot.Save(a, ms);
        a.StepFrames(2);
        var fa = (FluidState)a.State!.Modules[FluidModule.ModuleIdValue];
        using var b = new SimulationHost([new FluidModule()]);
        ms.Position = 0;
        Env3D.Simulation.Persistence.Snapshot.Load(b, ms);
        b.StepFrames(2);
        var fb = (FluidState)b.State!.Modules[FluidModule.ModuleIdValue];
        Assert.Equal(fa.Gas!.X, fb.Gas!.X);
        Assert.Equal(fa.Gas.U, fb.Gas.U);
    }

    [Fact]
    public void LiquidAndGas_CanShareScene()
    {
        var s = WaterOnFloor();
        var gas = GasOnFloor().Entities.Single(e => e.Name == "気体");
        gas.Transform = new Transform(new Vec3d(0.5, 0.06, 0), Quatd.Identity, new Vec3d(1, 1, 1));
        s.Entities.Add(gas);
        var f = FluidState.Build(s);
        Assert.Equal(1000, f.Solver!.Count);
        Assert.Equal(1000, f.Gas!.Count);
        Assert.Equal(2, f.Entities.Count);
    }
}
