using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Simulation.Control;

namespace Env3D.Validation.Tests.Bodies;

/// <summary>S05-T04: 剛体の接触・摩擦・反発 (V05-2, V05-3, V05-4)。</summary>
public sealed class ContactTests
{
    private static long _id;

    private static EntityDocument Entity(ShapeComponent shape, Vec3d pos, Quatd rot, PhysicalMaterialComponent pm, BodyComponent? body)
    {
        var e = new EntityDocument { Id = new EntityId(++_id), Name = $"e{_id}", Transform = new Transform(pos, rot, new Vec3d(1, 1, 1)) };
        e.SetComponent(CommonComponents.Shape, shape);
        e.SetComponent(CommonComponents.PhysicalMaterial, pm);
        if (body is not null) e.SetComponent(BodyComponent.Name, body);
        return e;
    }

    private static PhysicalMaterialComponent Fixed(PhysicalMaterialComponent pm) => new()
    {
        Restitution = pm.Restitution, StaticFriction = pm.StaticFriction, DynamicFriction = pm.DynamicFriction, Fixed = true,
    };

    private static SceneDocument NewScene()
    {
        var s = new SceneDocument();
        s.Settings.BaseDt = 1.0 / 240;
        return s;
    }

    [Theory]
    [InlineData(0.8)]
    [InlineData(0.5)]
    public void V05_2_BounceHeightRatio_IsRestitutionSquared(double e)
    {
        var s = NewScene();
        var pm = new PhysicalMaterialComponent { Restitution = e, StaticFriction = 0, DynamicFriction = 0 };
        s.Entities.Add(Entity(new ShapeComponent { Kind = "plane" }, Vec3d.Zero, Quatd.Identity, Fixed(pm), null));
        double r = 0.1, h0 = 1.0;
        s.Entities.Add(Entity(new ShapeComponent { Kind = "sphere", Radius = r }, new Vec3d(0, r + h0, 0), Quatd.Identity, pm, new BodyComponent()));
        using var host = new SimulationHost([new BodiesModule()]);
        host.Load(s);
        var b = XpbdTests.Bodies(host);
        // 1 回目の跳ね返りの頂点
        bool bounced = false; double peak = 0;
        for (int k = 0; k < 240 * 3; k++)
        {
            host.StepFrames(1);
            double y = b.Position[0].Y - r, vy = b.Velocity[0].Y;
            if (!bounced && vy > 0) bounced = true;
            if (bounced) { peak = Math.Max(peak, y); if (vy < 0) break; }
        }
        Assert.True(bounced);
        Assert.Equal(e * e, peak / h0, 0.02 * e * e);
    }

    /// <summary>傾けた固定の板 (箱) の上に箱を置く。</summary>
    private static (SimulationHost Host, Vec3d Down) Incline(double thetaDeg, double mus, double muk)
    {
        var s = NewScene();
        double th = thetaDeg * Math.PI / 180;
        var q = Quatd.FromAxisAngle(new Vec3d(0, 0, 1), th);
        var pm = new PhysicalMaterialComponent { Restitution = 0, StaticFriction = mus, DynamicFriction = muk };
        s.Entities.Add(Entity(new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(20, 0.5, 2) }, Vec3d.Zero, q, Fixed(pm), null));
        var up = q.Rotate(new Vec3d(0, 1, 0));
        s.Entities.Add(Entity(new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.2, 0.1, 0.2) }, up * (0.5 + 0.1), q, pm, new BodyComponent()));
        var host = new SimulationHost([new BodiesModule()]);
        host.Load(s);
        return (host, q.Rotate(new Vec3d(-1, 0, 0)));   // 斜面を下る向き
    }

    [Fact]
    public void V05_3_StaticFriction_HoldsBelowAngle()
    {
        // tan 20° = 0.364 < μs = 0.5
        var (host, down) = Incline(20, 0.5, 0.4);
        using var _ = host;
        var b = XpbdTests.Bodies(host);
        var p0 = b.Position[0];
        host.StepFrames(480);
        double slide = Vec3d.Dot(b.Position[0] - p0, down);
        Assert.True(Math.Abs(slide) < 1e-3, $"ずれ {slide}");
    }

    [Fact]
    public void V05_3_Sliding_AccelerationMatchesTheory()
    {
        double th = 35, mus = 0.5, muk = 0.3;   // tan 35° = 0.70 > 0.5
        var (host, down) = Incline(th, mus, muk);
        using var _ = host;
        var b = XpbdTests.Bodies(host);
        host.StepFrames(48);   // 滑り始めの過渡を除く
        double t0 = host.Time, v0 = Vec3d.Dot(b.Velocity[0], down);
        host.StepFrames(240);
        double a = (Vec3d.Dot(b.Velocity[0], down) - v0) / (host.Time - t0);
        double r = th * Math.PI / 180, g = 9.80665;
        double expect = g * (Math.Sin(r) - muk * Math.Cos(r));
        Assert.Equal(expect, a, 0.02 * expect);
    }

    [Fact]
    public void V05_4_StackOfTenBoxes_StaysForTenSeconds()
    {
        var s = NewScene();
        var pm = new PhysicalMaterialComponent { Restitution = 0, StaticFriction = 0.6, DynamicFriction = 0.5 };
        s.Entities.Add(Entity(new ShapeComponent { Kind = "plane" }, Vec3d.Zero, Quatd.Identity, Fixed(pm), null));
        double h = 0.1;
        for (int i = 0; i < 10; i++)
            s.Entities.Add(Entity(new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.2, h, 0.2) }, new Vec3d(0, h + 2 * h * i + 1e-4 * i, 0), Quatd.Identity, pm, new BodyComponent()));
        using var host = new SimulationHost([new BodiesModule()]);
        host.Load(s);
        var b = XpbdTests.Bodies(host);
        host.StepFrames(2400);   // 10 秒
        double height = 20 * h;
        for (int i = 0; i < 10; i++)
        {
            double lateral = Math.Sqrt(b.Position[i].X * b.Position[i].X + b.Position[i].Z * b.Position[i].Z);
            Assert.True(lateral < 0.01 * height, $"{i} 段目の横ずれ {lateral}");
            Assert.Equal(h + 2 * h * i, b.Position[i].Y, 0.01 * height);
        }
    }

    [Fact]
    public void Shapes_RestOnGround_WithoutSinking()
    {
        var s = NewScene();
        var pm = new PhysicalMaterialComponent { Restitution = 0.2 };
        s.Entities.Add(Entity(new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(10, 0.5, 10) }, new Vec3d(0, -0.5, 0), Quatd.Identity, Fixed(pm), null));
        string[] kinds = ["sphere", "box", "capsule", "cylinder"];
        for (int i = 0; i < kinds.Length; i++)
            s.Entities.Add(Entity(new ShapeComponent { Kind = kinds[i], Radius = 0.25, HalfHeight = 0.3, HalfExtents = new Vec3d(0.25, 0.25, 0.25) },
                new Vec3d(i * 1.5 - 2, 1, 0), Quatd.FromAxisAngle(new Vec3d(1, 0, 1), 0.4), pm, new BodyComponent()));
        using var host = new SimulationHost([new BodiesModule()]);
        host.Load(s);
        var b = XpbdTests.Bodies(host);
        host.StepFrames(240 * 4);
        for (int i = 0; i < kinds.Length; i++)
        {
            Assert.True(b.Velocity[i].Length < 0.05, $"{kinds[i]} が止まらない: {b.Velocity[i]}");
            Assert.True(b.Position[i].Y > 0.2, $"{kinds[i]} が沈んだ: {b.Position[i].Y}");
        }
    }
}
