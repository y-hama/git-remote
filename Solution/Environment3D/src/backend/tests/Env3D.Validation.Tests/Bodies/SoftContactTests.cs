using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Simulation.Control;

namespace Env3D.Validation.Tests.Bodies;

/// <summary>S05-T06: 変形体の接触 (固定物・剛体と。体積の保存 1% 以内、摩擦、剛体との押し合い)。</summary>
public sealed class SoftContactTests
{
    private static int _id;

    private static EntityDocument Entity(ShapeComponent shape, Vec3d pos, PhysicalMaterialComponent pm, BodyComponent? body)
    {
        var e = new EntityDocument { Id = new EntityId(++_id), Name = $"e{_id}", Transform = new Transform(pos, Quatd.Identity, new Vec3d(1, 1, 1)) };
        e.SetComponent(CommonComponents.Shape, shape);
        e.SetComponent(CommonComponents.PhysicalMaterial, pm);
        if (body is not null) e.SetComponent(BodyComponent.Name, body);
        return e;
    }

    private static SceneDocument WithGround(double mu = 0.5)
    {
        var s = new SceneDocument();
        s.Settings.BaseDt = 1.0 / 240;
        s.Entities.Add(Entity(new ShapeComponent { Kind = "plane" }, Vec3d.Zero,
            new PhysicalMaterialComponent { Fixed = true, StaticFriction = mu, DynamicFriction = mu }, null));
        return s;
    }

    private static PhysicalMaterialComponent Rubber(double mu = 0.5) => new()
    { YoungModulus = 1e5, PoissonRatio = 0.45, Density = 1000, StaticFriction = mu, DynamicFriction = mu };

    private static SimulationHost Run(SceneDocument s)
    {
        var h = new SimulationHost([new BodiesModule()]);
        h.Load(s);
        return h;
    }

    private static double Volume(SoftBodies soft)
    {
        double v = 0;
        for (int t = 0; t < soft.TetCount; t++) v += soft.F(t).Determinant * soft.RestVolume[t];
        return v;
    }

    [Fact]
    public void RubberBall_LandsOnGround_KeepsVolume()
    {
        var s = WithGround();
        s.Entities.Add(Entity(new ShapeComponent { Kind = "sphere", Radius = 0.2 }, new Vec3d(0, 0.5, 0), Rubber(),
            new BodyComponent { Kind = "deformable", Resolution = 6, Damping = 40 }));
        using var h = Run(s);
        var soft = XpbdTests.Bodies(h).Soft;
        double v0 = Volume(soft);
        double minY = double.PositiveInfinity;
        while (h.Time < 4)   // ゴムなのでしばらく弾む
        {
            h.StepFrames(1);
            minY = Math.Min(minY, soft.X.Min(p => p.Y));
        }
        Assert.True(minY > -2e-3, $"地面に {-minY} めり込んだ");
        // 縦には止まる (転がりの抵抗は扱わないので、形の偏りでわずかに転がることはある)
        double vy = soft.V.Average(v => v.Y), vx = soft.V.Average(v => v.X);
        Assert.True(Math.Abs(vy) < 0.02, $"上下に動いている ({vy} m/s、横 {vx} m/s)");
        double cy = soft.X.Average(p => p.Y);
        Assert.InRange(cy, 0.15, 0.21);   // 自重で少しつぶれて地面に乗る
        Assert.Equal(v0, Volume(soft), 0.01 * v0);
    }

    /// <summary>横に滑らせると、動摩擦で v0²/(2 μk g) 進んで止まる。</summary>
    [Fact]
    public void SlidingBlock_StopsByFriction()
    {
        double mu = 0.4, v0 = 2, g = 9.80665;
        var s = WithGround(mu);
        var half = new Vec3d(0.1, 0.1, 0.1);
        s.Entities.Add(Entity(new ShapeComponent { Kind = "box", HalfExtents = half }, new Vec3d(0, 0.1, 0), Rubber(mu),
            new BodyComponent { Kind = "deformable", Resolution = 4, Damping = 40, Velocity = new Vec3d(v0, 0, 0) }));
        using var h = Run(s);
        var soft = XpbdTests.Bodies(h).Soft;
        double x0 = soft.X.Average(p => p.X);
        h.StepFrames(480);
        double dist = soft.X.Average(p => p.X) - x0;
        double exact = v0 * v0 / (2 * mu * g);
        Assert.Equal(exact, dist, 0.15 * exact);
        double vmax = soft.V.Max(v => v.Length);
        Assert.True(vmax < 0.02, $"止まっていない ({vmax} m/s)");
    }

    /// <summary>剛体の箱の上に変形体が乗る (押し合いが双方向)。箱は沈まず、変形体は箱に乗る。</summary>
    [Fact]
    public void SoftOnRigidBox_StacksStably()
    {
        var s = WithGround();
        var boxHalf = new Vec3d(0.3, 0.1, 0.3);
        s.Entities.Add(Entity(new ShapeComponent { Kind = "box", HalfExtents = boxHalf }, new Vec3d(0, 0.1, 0),
            new PhysicalMaterialComponent { Density = 1000, StaticFriction = 0.5, DynamicFriction = 0.5, Restitution = 0 },
            new BodyComponent { Kind = "rigid" }));
        s.Entities.Add(Entity(new ShapeComponent { Kind = "sphere", Radius = 0.15 }, new Vec3d(0, 0.5, 0), Rubber(),
            new BodyComponent { Kind = "deformable", Resolution = 5, Damping = 40 }));
        using var h = Run(s);
        var b = XpbdTests.Bodies(h);
        h.StepFrames(480);
        Assert.Equal(0.1, b.Position[0].Y, 3e-3);
        Assert.True(b.Velocity[0].Length < 0.02);
        double minY = b.Soft.X.Min(p => p.Y);
        Assert.InRange(minY, 0.2 - 3e-3, 0.21);
    }
}
