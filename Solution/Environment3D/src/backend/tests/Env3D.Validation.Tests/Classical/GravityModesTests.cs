using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;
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

    /// <summary>
    /// S06-T06: 外力のない 2 体の公転で、classical.energy (保存系)・classical.angularMomentum・classical.centerOfMass が対象になり、
    /// 誤差が小さい。一様重力を入れると角運動量・重心は対象外になる。
    /// </summary>
    [Fact]
    public void ClassicalInvariants_TwoBodyOrbit()
    {
        SceneDocument Scene(Vec3d g)
        {
            var s = new SceneDocument();
            s.Settings.BaseDt = 1e-3;
            s.Settings.Gravity = g;
            s.Settings.MutualGravity = true;
            s.Settings.GravitationalConstant = 1;
            // 質量 1 と 0.5、距離 1.5 の円軌道 (相対速度 √(G·M/r) = 1)、重心は動く (全体に 0.2 の速度)
            s.Entities.Add(Ball(1, new Vec3d(-0.5, 0, 0), new Vec3d(0.2, -1.0 / 3, 0), 1));
            s.Entities.Add(Ball(2, new Vec3d(1.0, 0, 0), new Vec3d(0.2, 2.0 / 3, 0), 0.5));
            return s;
        }
        var host = new SimulationHost([new BodiesModule()]);
        var mon = new InvariantMonitor(host, new DiagnosticsHub());
        host.Load(Scene(Vec3d.Zero));
        using var _ = host;
        host.StepFrames(2000);
        InvariantTrack T(string k) => mon.Tracks.Single(x => x.Invariant.Key == k);
        foreach (var k in new[] { "classical.energy", "classical.angularMomentum", "classical.centerOfMass" })
        {
            Assert.True(T(k).Applicable, $"{k} は対象のはず");
            Assert.True(T(k).MaxError < 1e-6, $"{k} の誤差 {T(k).MaxError:E2}");
        }
        host.Load(Scene(new Vec3d(0, -1, 0)));
        host.StepFrames(10);
        Assert.False(T("classical.angularMomentum").Applicable);
        Assert.False(T("classical.centerOfMass").Applicable);
        Assert.True(T("classical.energy").Applicable);
    }

    /// <summary>S06-T11: 質点が 1 万個を超えると Barnes-Hut。GPU の装置を渡すと木の辿りを GPU で行い、CPU と同じ動き (丸めの違い程度)。</summary>
    [Fact]
    public void ManyBodies_GpuBarnesHut_MatchesCpu()
    {
        var s = new SceneDocument();
        s.Settings.BaseDt = 1e-3;
        s.Settings.Gravity = Vec3d.Zero;
        s.Settings.MutualGravity = true;
        s.Settings.GravitationalConstant = 1;
        s.Settings.IntegrationRoute = "conservative";
        var rng = new Random(3);
        for (int i = 0; i < Gravitation.DirectLimit + 200; i++)
            s.Entities.Add(Ent(i + 1, new Vec3d(rng.NextDouble() * 100, rng.NextDouble() * 100, rng.NextDouble() * 100),
                (CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 0.01 }),
                (CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Mass = 1 }),
                (BodyComponent.Name, new BodyComponent { Kind = "rigid" })));
        using var dev = Env3D.Compute.ComputeDevice.Create(Env3D.Compute.DevicePreference.Cpu);
        Vec3d[] Run(bool gpu)
        {
            using var h = new SimulationHost([new BodiesModule()]);
            h.Load(s);
            var b = XpbdTests.Bodies(h);
            if (gpu) b.GravityAccelerator = dev.Accelerator;   // 試験では CPU の ILGPU を GPU の代わりに使う
            h.StepFrames(2);
            Assert.Equal(gpu, b.GpuGravity is not null);
            return [.. b.Position];
        }
        var cpu = Run(false);
        var gpu = Run(true);
        double worst = 0;
        for (int i = 0; i < cpu.Length; i++) worst = Math.Max(worst, (cpu[i] - gpu[i]).Length);
        Assert.True(worst < 1e-12, $"位置の差の最大 {worst:E2} m");
    }
}
