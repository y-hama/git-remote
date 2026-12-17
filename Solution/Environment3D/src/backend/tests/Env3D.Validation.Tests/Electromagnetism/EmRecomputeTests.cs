using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Electromagnetism;
using Env3D.Physics.Electromagnetism.Fields;
using Env3D.Physics.Electromagnetism.Particles;
using Env3D.Simulation.Control;
using Env3D.Simulation.Modules;
using Env3D.Simulation.Persistence;

namespace Env3D.Validation.Tests.Electromagnetism;

/// <summary>精密再計算への対応 (設計 07 §8 S07-T06、06 §6.3)。</summary>
public sealed class EmRecomputeTests
{
    private static readonly PhysicalConstantsDocument K = new();

    /// <summary>
    /// 規則的な系: 磁気ミラーの中で往復する陽子と、一様な E×B の中の電子。刻みを 1/4 にした再計算と、画面の状態の差が
    /// 系の大きさの 1e-6 以内で、警告は出ない (場が一様でないミラーでは刻みによる差が出る)。
    /// </summary>
    [Fact]
    public void RegularSystem_AgreesAfterRefinement()
    {
        var s = new SceneDocument();
        s.Settings.Gravity = Vec3d.Zero;
        var mirror = new EntityDocument { Id = new EntityId(10), Name = "ミラー" };
        mirror.SetComponent(ElectromagneticFieldComponent.Name, new ElectromagneticFieldComponent { Kind = "mirror", Radius = 0.3, Length = 1, Current = 87600 });
        s.Entities.Add(mirror);
        var p = new EntityDocument { Id = new EntityId(1), Name = "陽子" };
        p.SetComponent(ParticleSetComponent.Name, new ParticleSetComponent { Species = "proton", Count = 1, Distribution = "point", Velocity = new Vec3d(1.2e4, 1.6e4, 0) });
        s.Entities.Add(p);
        var e = new EntityDocument { Id = new EntityId(2), Name = "電子", Transform = new Transform(new Vec3d(0, 0, 0.05), Quatd.Identity, new Vec3d(1, 1, 1)) };
        e.SetComponent(ParticleSetComponent.Name, new ParticleSetComponent { Species = "electron", Count = 1, Distribution = "point", Velocity = new Vec3d(0, 0, 1e3), Interacting = false });
        s.Entities.Add(e);
        // 基本刻みは安定条件 (陽子のサイクロトロン周期の 1/20、ミラーの端の強い磁場で) に任せる
        s.Settings.BaseDt = 1e-6;
        var modules = new List<IPhysicsModule> { new ElectromagnetismModule() };
        using var host = new SimulationHost(modules);
        var log = new RunLog(host);
        host.Load(s);
        host.StepFrames(3000);
        using var re = Recomputation.Run(log.Snapshot()!, modules, null, new Refinement(4), host);
        var r = re.Result;
        Assert.Equal(2, r.Compared);
        Assert.Equal(host.Time, r.ReachedTime, 12);
        Assert.True(r.Steps >= 4 * host.Step.Value);
        Assert.True(r.RelativeDiff > 0, "再計算で刻みが細かくなっていない");
        Assert.True(r.RelativeDiff < 1e-6, $"差が大きい: {r.RelativeDiff:E2} (位置 {r.MaxPositionDiff:E2} m)");
        Assert.False(r.Warning);
    }

    [Fact]
    public void Refined_ScalesStableDt()
    {
        var m = (ElectromagnetismModule)new ElectromagnetismModule().Refined(new Refinement(8));
        var s = new SceneDocument();
        var f = new EntityDocument { Id = new EntityId(1), Name = "場" };
        f.SetComponent(ElectromagneticFieldComponent.Name, new ElectromagneticFieldComponent { B = new Vec3d(0, 0, 1) });
        s.Entities.Add(f);
        var p = new EntityDocument { Id = new EntityId(2), Name = "電子" };
        p.SetComponent(ParticleSetComponent.Name, new ParticleSetComponent { Count = 1, Distribution = "point" });
        s.Entities.Add(p);
        var st = EmState.Build(s);
        var ctx = new ModuleContext(s, null);
        Assert.Equal(new ElectromagnetismModule().CreateStepper(ctx).MaxStableDt(st) / 8, m.CreateStepper(ctx).MaxStableDt(st), 1e-25);
    }
}
