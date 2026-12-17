using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Classical.Orbits;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Simulation.Control;
using Env3D.Simulation.Persistence;

namespace Env3D.Validation.Tests.Classical;

/// <summary>粒子群 (設計 06 §3、銀河・星団のサンプル用)。</summary>
public sealed class CloudTests
{
    private static SceneDocument Scene(params ParticleCloudComponent[] clouds)
    {
        var s = new SceneDocument();
        s.Settings.BaseDt = 1e-3;
        s.Settings.Gravity = Vec3d.Zero;
        s.Settings.MutualGravity = true;
        s.Settings.GravitationalConstant = 1;
        for (int k = 0; k < clouds.Length; k++)
        {
            var e = new EntityDocument { Id = new EntityId(k + 1), Name = $"群 {k + 1}", Transform = new Transform(new Vec3d(5 * k, 0, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
            e.SetComponent(ParticleCloudComponent.Name, clouds[k]);
            s.Entities.Add(e);
        }
        return s;
    }

    private static BodiesState State(SimulationHost h) => (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue];

    /// <summary>プラマー球の釣り合いの速度: ビリアル比 2K/|W| ≈ 1 (質点 4000、軟化の影響を除くため軟化長を小さく)。同じ種なら同じ配置。</summary>
    [Fact]
    public void Plummer_IsInVirialEquilibrium_AndDeterministic()
    {
        var c = new ParticleCloudComponent { Count = 4000, Scale = 1, TotalMass = 1, Softening = 1e-4, Seed = 7 };
        var (x, v) = Clouds.Generate(c, 1);
        var p = new Particles(x, v, [.. Enumerable.Repeat(1.0 / c.Count, c.Count)]);
        double k = 0;
        for (int i = 0; i < p.Count; i++) k += 0.5 * p.M[i] * v[i].LengthSquared;
        double w = new DirectGravity(1).Potential(p);
        double ratio = 2 * k / Math.Abs(w);
        Assert.InRange(ratio, 0.9, 1.1);
        Assert.Equal(x, Clouds.Generate(c, 1).X);
        Assert.Equal(Vec3d.Zero, x.Aggregate(Vec3d.Zero, (s, a) => s + a) / x.Length, new Vec3dComparer(1e-12));
    }

    /// <summary>粒子群だけの系: 保存系で積分され、エネルギー・運動量・角運動量が保たれる。円盤は回る。</summary>
    [Fact]
    public void Cloud_ConservesEnergyAndMomentum()
    {
        var scene = Scene(
            new ParticleCloudComponent { Count = 300, Distribution = "plummer", Scale = 1, Seed = 1 },
            new ParticleCloudComponent { Count = 300, Distribution = "disk", Scale = 1, Seed = 2, Velocity = new Vec3d(-0.2, 0, 0) });
        using var h = new SimulationHost([new BodiesModule()]);
        h.Load(scene);
        var b = State(h);
        Assert.Equal(600, b.Clouds.Count);
        double e0 = BodiesMonitoring.TotalEnergy(b);
        var p0 = BodiesMonitoring.Momentum(b); var l0 = BodiesMonitoring.AngularMomentum(b);
        h.StepFrames(500);
        double e1 = BodiesMonitoring.TotalEnergy(b);
        Assert.True(Math.Abs(e1 - e0) / Math.Abs(e0) < 1e-4, $"エネルギーの相対変化 {Math.Abs(e1 - e0) / Math.Abs(e0):E2}");
        double pScale = b.Clouds.M.Select((m, i) => m * b.Clouds.V[i].Length).Sum();
        Assert.True((BodiesMonitoring.Momentum(b) - p0).Length / pScale < 1e-12);
        Assert.True((BodiesMonitoring.AngularMomentum(b) - l0).Length / l0.Length < 1e-10);
        Assert.Contains(b.Clouds.Items, c => c.Entity == new EntityId(2));
        Assert.True(b.ConservedActive, "保存系だけの監視になっていない");
    }

    /// <summary>スナップショットから続けると、そのまま続けたのとビット単位で同じ。</summary>
    [Fact]
    public void Cloud_SnapshotContinuationIsBitIdentical()
    {
        var scene = Scene(new ParticleCloudComponent { Count = 200, Seed = 3 });
        using var a = new SimulationHost([new BodiesModule()]);
        a.Load(scene);
        a.StepFrames(50);
        using var ms = new MemoryStream();
        Snapshot.Save(a, ms);
        a.StepFrames(50);
        ms.Position = 0;
        using var b = new SimulationHost([new BodiesModule()]);
        Snapshot.Load(b, ms);
        b.StepFrames(50);
        Assert.Equal(State(a).Clouds.X, State(b).Clouds.X);
        Assert.Equal(State(a).Clouds.V, State(b).Clouds.V);
    }

    /// <summary>不正な値は読み込みで分かりやすく止まる。</summary>
    [Fact]
    public void Cloud_InvalidValues()
    {
        using var h = new SimulationHost([new BodiesModule()]);
        var ex = Assert.Throws<ArgumentException>(() => h.Load(Scene(new ParticleCloudComponent { Count = 10, Distribution = "cube" })));
        Assert.Contains("エンティティ 1: 未知の分布", ex.Message);
        ex = Assert.Throws<ArgumentException>(() => h.Load(Scene(new ParticleCloudComponent { Count = 10, TotalMass = 0 })));
        Assert.Contains("全質量", ex.Message);
    }

    private sealed class Vec3dComparer(double tol) : IEqualityComparer<Vec3d>
    {
        public bool Equals(Vec3d a, Vec3d b) => (a - b).Length <= tol;
        public int GetHashCode(Vec3d v) => 0;
    }
}
