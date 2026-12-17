using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;

namespace Env3D.Validation.Tests.Bodies;

/// <summary>S05-T08: 物体モジュールの監視量 (エネルギー収支・運動量・めり込み)。</summary>
public sealed class MonitoringTests
{
    private static int _id;

    private static EntityDocument Ent(string kind, Vec3d pos, BodyComponent body, PhysicalMaterialComponent? pm = null, double r = 0.2)
    {
        var e = new EntityDocument { Id = new EntityId(++_id), Name = $"e{_id}", Transform = new Transform(pos, Quatd.Identity, new Vec3d(1, 1, 1)) };
        e.SetComponent(CommonComponents.Shape, kind == "box"
            ? new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(r, r, r) }
            : new ShapeComponent { Kind = "sphere", Radius = r });
        e.SetComponent(CommonComponents.PhysicalMaterial, pm ?? new PhysicalMaterialComponent { YoungModulus = 1e5, PoissonRatio = 0.4, Restitution = 0.5 });
        e.SetComponent(BodyComponent.Name, body);
        return e;
    }

    private static (SimulationHost Host, InvariantMonitor Monitor) Run(SceneDocument s)
    {
        var h = new SimulationHost([new BodiesModule()]);
        var m = new InvariantMonitor(h, new DiagnosticsHub());
        h.Load(s);
        return (h, m);
    }

    private static InvariantTrack Track(InvariantMonitor m, string key) => m.Tracks.Single(t => t.Invariant.Key == key);

    private static SceneDocument ZeroG()
    {
        var s = new SceneDocument();
        s.Settings.BaseDt = 1.0 / 240;
        s.Settings.Gravity = Vec3d.Zero;
        return s;
    }

    [Fact]
    public void FreeFall_EnergyBalanceExact()
    {
        var s = new SceneDocument();
        s.Settings.BaseDt = 1.0 / 240;
        s.Entities.Add(Ent("box", new Vec3d(0, 10, 0), new BodyComponent { Kind = "rigid", AngularVelocity = new Vec3d(1, 2, 3) }));
        s.Entities.Add(Ent("sphere", new Vec3d(2, 10, 0), new BodyComponent { Kind = "deformable", Resolution = 4 }));
        var (h, m) = Run(s);
        using var _ = h;
        h.StepFrames(120);
        Assert.True(Track(m, "deformable.energyBalance").MaxError < 1e-6, $"{Track(m, "deformable.energyBalance").MaxError}");
        Assert.False(Track(m, "deformable.momentum").Applicable);   // 重力があるので対象外
    }

    [Fact]
    public void ZeroGravityCollisions_ConserveMomentum()
    {
        var s = ZeroG();
        s.Entities.Add(Ent("sphere", new Vec3d(-1, 0, 0), new BodyComponent { Kind = "rigid", Velocity = new Vec3d(3, 0.1, 0) }));
        s.Entities.Add(Ent("box", new Vec3d(1, 0.05, 0), new BodyComponent { Kind = "rigid", Velocity = new Vec3d(-1, 0, 0) }));
        s.Entities.Add(Ent("sphere", new Vec3d(0, 1.2, 0), new BodyComponent { Kind = "deformable", Resolution = 4, Velocity = new Vec3d(0, -3, 0) }));
        s.Entities.Add(Ent("sphere", new Vec3d(0.1, -1.2, 0), new BodyComponent { Kind = "rigid", Velocity = new Vec3d(0, 2, 0) }));
        var (h, m) = Run(s);
        using var _ = h;
        h.StepFrames(240);
        var t = Track(m, "deformable.momentum");
        Assert.True(t.Applicable);
        Assert.True(t.MaxError < 1e-9, $"運動量の誤差 {t.MaxError}");
        Assert.True(Track(m, "deformable.energyBalance").MaxError < 1e-3);
        Assert.True(Track(m, "deformable.penetration").MaxError < 1e-2, $"めり込み {Track(m, "deformable.penetration").MaxError}");
    }

    [Fact]
    public void EnergyCreation_IsDetected()
    {
        var s = ZeroG();
        s.Entities.Add(Ent("sphere", Vec3d.Zero, new BodyComponent { Kind = "rigid", Velocity = new Vec3d(1, 0, 0) }));
        var (h, m) = Run(s);
        using var _ = h;
        h.StepFrames(10);
        Assert.True(Track(m, "deformable.energyBalance").MaxError < 1e-12);
        XpbdTests.Bodies(h).Velocity[0] *= 1.01;   // 計算の誤りの代わり: エネルギーが 2% 増える
        h.StepFrames(20);   // 監視は数ステップおき
        Assert.InRange(Track(m, "deformable.energyBalance").LastError, 0.015, 0.025);
        Assert.InRange(Track(m, "deformable.momentum").LastError, 0.009, 0.011);
    }

    [Fact]
    public void RestingOnGround_PenetrationSmall()
    {
        var s = new SceneDocument();
        s.Settings.BaseDt = 1.0 / 240;
        var g = new EntityDocument { Id = new EntityId(++_id), Name = "床", Transform = Transform.Identity };
        g.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "plane" });
        g.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Fixed = true });
        s.Entities.Add(g);
        s.Entities.Add(Ent("box", new Vec3d(0, 0.2, 0), new BodyComponent { Kind = "rigid" }));
        s.Entities.Add(Ent("sphere", new Vec3d(1, 0.2, 0), new BodyComponent { Kind = "deformable", Resolution = 4, Damping = 20 }));
        var (h, m) = Run(s);
        using var _ = h;
        h.StepFrames(240);
        Assert.True(Track(m, "deformable.penetration").LastError < 1e-4, $"{Track(m, "deformable.penetration").LastError}");
        Assert.True(Track(m, "deformable.energyBalance").MaxError < 1e-3);
    }

    [Fact]
    public void Dragging_CountsAsExternalWork_AndPausesMomentum()
    {
        var s = ZeroG();
        s.Entities.Add(Ent("box", Vec3d.Zero, new BodyComponent { Kind = "rigid" }));
        var (h, m) = Run(s);
        using var _ = h;
        h.Enqueue(new DragCommand("begin", new Vec3d(0, 0, 5), new Vec3d(0, 0, -1), new Vec3d(0, 0, -1)));
        h.StepFrames(1);
        h.Enqueue(new DragCommand("move", new Vec3d(0, 0, 5), new Vec3d(0.2, 0, -1).Normalized(), new Vec3d(0, 0, -1)));
        h.StepFrames(30);
        Assert.False(Track(m, "deformable.momentum").Applicable);
        Assert.True(XpbdTests.Bodies(h).ExternalWork > 0);
        h.Enqueue(new DragCommand("end", Vec3d.Zero, new Vec3d(0, 0, -1), new Vec3d(0, 0, -1)));
        h.StepFrames(30);
        Assert.True(Track(m, "deformable.momentum").Applicable);
        Assert.True(Track(m, "deformable.momentum").LastError < 1e-9);
        Assert.True(Track(m, "deformable.energyBalance").MaxError < 1e-6, $"{Track(m, "deformable.energyBalance").MaxError}");
    }

    [Fact]
    public void Approximations_ReportCoarseMeshAndSoftPairs()
    {
        var s = ZeroG();
        s.Entities.Add(Ent("sphere", Vec3d.Zero, new BodyComponent { Kind = "deformable", Resolution = 2 }));
        var (h, _) = Run(s);
        using var _h = h;
        var b = XpbdTests.Bodies(h);
        var apx = new BodiesModule().Approximations.ToDictionary(a => a.Key);
        Assert.False(apx["deformable.tetDiscretization"].Check!(b).InRange);
        Assert.True(apx["deformable.noSoftSoftContact"].Check!(b).InRange);

        var s2 = ZeroG();
        s2.Entities.Add(Ent("sphere", Vec3d.Zero, new BodyComponent { Kind = "deformable", Resolution = 8 }));
        s2.Entities.Add(Ent("sphere", new Vec3d(1, 0, 0), new BodyComponent { Kind = "deformable", Resolution = 8 }));
        var (h2, _) = Run(s2);
        using var _h2 = h2;
        var b2 = XpbdTests.Bodies(h2);
        Assert.True(apx["deformable.tetDiscretization"].Check!(b2).InRange);
        var pair = apx["deformable.noSoftSoftContact"].Check!(b2);
        Assert.False(pair.InRange);
        Assert.Equal(2, pair.Entities!.Count);
    }
}
