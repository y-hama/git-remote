using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Simulation.Control;
using Env3D.Simulation.Persistence;

namespace Env3D.Validation.Tests.Bodies;

/// <summary>S05-T07: 引っ張り操作 (設計 05 §3.4)。履歴に記録され、再生で同じ結果になる。</summary>
public sealed class DragTests
{
    internal static SceneDocument Scene()
    {
        var s = new SceneDocument();
        s.Settings.BaseDt = 1.0 / 240;
        var ground = new EntityDocument { Id = new EntityId(1), Name = "床", Transform = Transform.Identity };
        ground.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "plane" });
        ground.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Fixed = true });
        s.Entities.Add(ground);
        var box = new EntityDocument { Id = new EntityId(2), Name = "箱", Transform = new Transform(new Vec3d(-1, 0.25, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        box.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.25, 0.25, 0.25) });
        box.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Density = 500 });
        box.SetComponent(BodyComponent.Name, new BodyComponent { Kind = "rigid" });
        s.Entities.Add(box);
        var ball = new EntityDocument { Id = new EntityId(3), Name = "ゴム", Transform = new Transform(new Vec3d(1, 0.2, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        ball.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 0.2 });
        ball.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { YoungModulus = 3e4, PoissonRatio = 0.4, Density = 1000 });
        ball.SetComponent(BodyComponent.Name, new BodyComponent { Kind = "deformable", Resolution = 4, Damping = 20 });
        s.Entities.Add(ball);
        return s;
    }

    private static readonly Vec3d Forward = new(0, 0, -1);

    /// <summary>真上の点を正面 (+z 側) から見てつかみ、上に持ち上げる操作。</summary>
    internal static void Drive(SimulationHost h, double x, int from, int to)
    {
        var eye = new Vec3d(x, 0.3, 5);
        for (int step = from; step < to; step++)
        {
            if (step == 10) h.Enqueue(new DragCommand("begin", eye, new Vec3d(0, 0, -1), Forward));
            if (step > 10 && step < 300 && step % 5 == 0)
            {
                double y = 0.3 + Math.Min(1.0, (step - 10) / 120.0);
                h.Enqueue(new DragCommand("move", eye, (new Vec3d(x, y, 0) - eye).Normalized(), Forward));
            }
            if (step == 300) h.Enqueue(new DragCommand("end", Vec3d.Zero, Forward, Forward));
            h.StepFrames(1);
        }
    }

    private static SimulationHost NewHost() => new([new BodiesModule()]);

    [Fact]
    public void DragRigid_LiftsTowardCursor()
    {
        using var h = NewHost();
        h.Load(Scene());
        Drive(h, -1, 0, 290);
        var b = XpbdTests.Bodies(h);
        Assert.NotNull(b.Drag);
        Assert.Equal(0, b.Drag!.Rigid);
        // つかんだ点は、ばねの目標の下 (自重のたわみ g/ω² ≈ 6 cm) にぶら下がる。箱はその点のまわりに振り子として揺れてよい
        var grab = b.Position[0] + b.Rotation[0].Rotate(b.Drag.Local);
        Assert.True(b.Drag.Target.Y > 1.2, $"目標 {b.Drag.Target}");
        Assert.True((grab - b.Drag.Target).Length < 0.15, $"つかんだ点 {grab} が目標 {b.Drag.Target} から離れている");
        Assert.True(b.Position[0].Y > 0.9, "持ち上がっていない");
        Drive(h, -1, 290, 600);
        Assert.Null(b.Drag);
        Assert.Equal(0.25, b.Position[0].Y, 0.01);   // 離すと落ちて床に戻る
    }

    [Fact]
    public void DragSoft_LiftsByGrabbedPoint()
    {
        using var h = NewHost();
        h.Load(Scene());
        var b = XpbdTests.Bodies(h);
        Drive(h, 1, 0, 11);
        var d = b.Drag!;
        Assert.NotNull(d);
        Assert.Equal(3, d.Nodes.Length);
        Vec3d Grab() => d.Nodes.Select((n, k) => b.Soft.X[n] * d.Weights[k]).Aggregate(Vec3d.Zero, (a, v) => a + v);
        Vec3d Center() => b.Soft.X.Aggregate(Vec3d.Zero, (a, v) => a + v) * (1.0 / b.Soft.NodeCount);
        double r0 = (Grab() - Center()).Length;
        Drive(h, 1, 11, 290);
        Assert.True(b.Soft.X.Min(p => p.Y) > 0.5, "持ち上がっていない");
        Assert.True((Grab() - d.Target).Length < 0.15, $"つかんだ点 {Grab()} が目標 {d.Target} から離れている");
        double r = (Grab() - Center()).Length;
        Assert.True(r > r0, $"床でつぶれた形から戻っていない (つかんだ点と中心の距離 {r0} → {r})");
    }

    [Fact]
    public void Drag_IsRecorded_AndReplaysBitIdentically()
    {
        using var a = NewHost();
        var log = new RunLog(a);
        a.Load(Scene());
        Drive(a, 1, 0, 200);
        Drive(a, -1, 200, 400);
        var run = log.Snapshot()!;
        Assert.Contains(run.Commands, c => c.Type == DragCommand.Begin);
        Assert.Contains(run.Commands, c => c.Type == DragCommand.Move);
        var ba = XpbdTests.Bodies(a);

        using var b = NewHost();
        RunLog.Replay(b, run, CommandFactory.FromModules([new BodiesModule()]), 400);
        var bb = XpbdTests.Bodies(b);
        Assert.Equal(ba.Position, bb.Position);
        Assert.Equal(ba.Rotation, bb.Rotation);
        Assert.Equal(ba.Soft.X, bb.Soft.X);
    }

    [Fact]
    public void BeginOnEmptySpace_DoesNothing()
    {
        using var h = NewHost();
        h.Load(Scene());
        h.Enqueue(new DragCommand("begin", new Vec3d(0, 5, 5), new Vec3d(0, 0, -1), Forward));
        h.StepFrames(1);
        Assert.Null(XpbdTests.Bodies(h).Drag);
    }
}
