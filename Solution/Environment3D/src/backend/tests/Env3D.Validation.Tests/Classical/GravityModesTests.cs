using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Simulation.Control;
using Env3D.Validation.Tests.Bodies;

namespace Env3D.Validation.Tests.Classical;

/// <summary>重力の扱いの整合 (設計 06 §1.1、V06-12)。</summary>
public sealed class GravityModesTests
{
    private static EntityDocument Ent(long id, Vec3d pos, params (string, object)[] comps)
    {
        var e = new EntityDocument { Id = new EntityId(id), Name = $"e{id}", Transform = new Transform(pos, Quatd.Identity, new Vec3d(1, 1, 1)) };
        foreach (var (n, v) in comps) e.SetComponent(n, v);
        return e;
    }

    private static EntityDocument Ball(long id, Vec3d pos, Vec3d vel, double mass, double r = 0.05) =>
        Ent(id, pos, (CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = r }),
            (CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Mass = mass }),
            (BodyComponent.Name, new BodyComponent { Kind = "rigid", Velocity = vel }));

    private static IReadOnlyDictionary<string, Env3D.Simulation.Modules.ApproximationDescriptor> Apx =>
        new BodiesModule().Approximations.ToDictionary(a => a.Key);

    /// <summary>V06-12 (1): 地球を天体 (固定した重力源) として置くと、地表付近の落下が g = GM/r² と 1e-4 で一致する。</summary>
    [Fact]
    public void EarthAsBody_MatchesUniformGravity()
    {
        const double R = 6.371e6, M = 5.972e24, G = 6.67430e-11, h0 = 10;
        var s = new SceneDocument();
        s.Settings.BaseDt = 1.0 / 240;
        s.Settings.Gravity = Vec3d.Zero;
        s.Settings.MutualGravity = true;
        s.Entities.Add(Ent(1, new Vec3d(0, -R, 0), (CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = R }),
            (CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Fixed = true, Mass = M })));
        s.Entities.Add(Ball(2, new Vec3d(0, h0, 0), Vec3d.Zero, 1));
        var host = new SimulationHost([new BodiesModule()]);
        host.Load(s);
        using var _ = host;
        host.StepFrames(240);
        double y = XpbdTests.Bodies(host).Position[0].Y;
        double g = G * M / ((R + h0) * (R + h0));
        double fall = h0 - y, expect = 0.5 * g * 1.0 * 1.0;
        Assert.True(Math.Abs(fall - expect) / expect < 1e-4, $"1 秒の落下 {fall:F6} m、一様重力なら {expect:F6} m");
        // 天体を置いて一様重力は 0 なので、一様重力の近似は使っていない。固定した重力源は範囲内
        var b = XpbdTests.Bodies(host);
        Assert.False(Apx["gravity.uniform"].InUse!(b));
        Assert.True(Apx["gravity.fixedSource"].InUse!(b));
        Assert.True(Apx["gravity.fixedSource"].Check!(b).InRange);
    }

    /// <summary>V06-12 (2): 高さ R の物体では、一様重力の近似が範囲外 (警告)。天体を置いて一様重力も使うと二重として範囲外。</summary>
    [Fact]
    public void UniformGravity_OutOfRangeWhenTall()
    {
        var s = new SceneDocument();
        s.Entities.Add(Ball(1, Vec3d.Zero, Vec3d.Zero, 1));
        s.Entities.Add(Ball(2, new Vec3d(0, 10, 0), Vec3d.Zero, 1));
        var host = new SimulationHost([new BodiesModule()]);
        host.Load(s);
        using var _ = host;
        Assert.True(Apx["gravity.uniform"].Check!(XpbdTests.Bodies(host)).InRange);

        var tall = new SceneDocument();
        tall.Entities.Add(Ball(1, Vec3d.Zero, Vec3d.Zero, 1));
        tall.Entities.Add(Ball(2, new Vec3d(0, 6.371e6, 0), Vec3d.Zero, 1));
        host.Load(tall);
        Assert.False(Apx["gravity.uniform"].Check!(XpbdTests.Bodies(host)).InRange);

        var twice = new SceneDocument();
        twice.Settings.MutualGravity = true;
        twice.Entities.Add(Ent(1, new Vec3d(0, -6.371e6, 0), (CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 6.371e6 }),
            (CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Fixed = true, Mass = 5.972e24 })));
        twice.Entities.Add(Ball(2, new Vec3d(0, 1, 0), Vec3d.Zero, 1));
        host.Load(twice);
        var r = Apx["gravity.uniform"].Check!(XpbdTests.Bodies(host));
        Assert.False(r.InRange);
        Assert.Contains("二重", r.Reason);
    }

    /// <summary>
    /// V06-12 (3): 一様重力・固定した重力源・万有引力をすべて使い、宙を飛ぶ剛体 (経路 B) の全エネルギーが保存 (1e-6)。
    /// 単位を簡単にするため G = 1。
    /// </summary>
    [Fact]
    public void AllGravityModes_EnergyConserved()
    {
        var s = new SceneDocument();
        s.Settings.BaseDt = 1e-3;
        s.Settings.Gravity = new Vec3d(0, -0.5, 0);
        s.Settings.MutualGravity = true;
        s.Settings.GravitationalConstant = 1;
        s.Entities.Add(Ent(1, Vec3d.Zero, (CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 0.1 }),
            (CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Fixed = true, Mass = 10 })));
        s.Entities.Add(Ball(2, new Vec3d(2, 0, 0), new Vec3d(0, 0.3, 2.2), 0.1));
        s.Entities.Add(Ball(3, new Vec3d(-2.5, 0.5, 0), new Vec3d(0, 0, -2), 0.05));
        var host = new SimulationHost([new BodiesModule()]);
        host.Load(s);
        using var _ = host;
        double e0 = BodiesMonitoring.TotalEnergy(XpbdTests.Bodies(host)), worst = 0;
        double scale = Math.Abs(BodiesMonitoring.PotentialEnergy(XpbdTests.Bodies(host))) + BodiesMonitoring.KineticEnergy(XpbdTests.Bodies(host));
        for (int f = 0; f < 3000; f++)
        {
            host.StepFrames(1);
            var b = XpbdTests.Bodies(host);
            Assert.True(b.Conservative.All(c => c), "宙を飛んでいるので経路 B のはず");
            worst = Math.Max(worst, Math.Abs(BodiesMonitoring.TotalEnergy(b) - e0) / scale);
        }
        Assert.True(worst < 1e-6, $"全エネルギーの相対誤差 {worst:E2}");
    }
}
