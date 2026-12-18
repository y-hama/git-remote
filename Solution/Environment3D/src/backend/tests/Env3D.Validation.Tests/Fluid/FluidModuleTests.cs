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
        int n = 0; f.ReadParticles((id, pos, r) => { Assert.Equal(new EntityId(2), id); n += pos.Length; });
        Assert.Equal(1000, n);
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
}
