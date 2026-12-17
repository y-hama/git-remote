using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Electromagnetism;
using Env3D.Physics.Electromagnetism.Particles;
using Env3D.Simulation.Control;

namespace Env3D.Validation.Tests.Electromagnetism;

/// <summary>荷電粒子群と電荷の部品 (設計 07 §2、S07-T01)。</summary>
public sealed class ParticleSetTests
{
    private static readonly PhysicalConstantsDocument K = new();

    private static SceneDocument Scene(ParticleSetComponent p, Vec3d? at = null)
    {
        var s = new SceneDocument();
        var e = new EntityDocument { Id = new EntityId(1), Name = "粒子", Transform = new Transform(at ?? Vec3d.Zero, Quatd.Identity, new Vec3d(1, 1, 1)) };
        e.SetComponent(ParticleSetComponent.Name, p);
        s.Entities.Add(e);
        return s;
    }

    [Fact]
    public void Species_UseSceneConstants()
    {
        Assert.Equal((K.ElectronMass, -K.ElementaryCharge), new ParticleSetComponent { Species = "electron" }.Particle(K));
        Assert.Equal((K.ProtonMass, K.ElementaryCharge), new ParticleSetComponent { Species = "proton" }.Particle(K));
        Assert.Equal((K.ElectronMass, K.ElementaryCharge), new ParticleSetComponent { Species = "positron" }.Particle(K));
        Assert.Equal((4e-27, 2 * K.ElementaryCharge), new ParticleSetComponent { Species = "custom", Mass = 4e-27, ChargeNumber = 2 }.Particle(K));
        var k2 = new PhysicalConstantsDocument { ElementaryCharge = 1 };
        Assert.Equal(-1, new ParticleSetComponent().Particle(k2).Q);
        Assert.Equal(3 * 1.602176634e-19, new ChargeComponent { Value = 3, Unit = "e" }.Coulombs(1.602176634e-19));
        Assert.Equal(2e-6, new ChargeComponent { Value = 2e-6 }.Coulombs(1.602176634e-19));
    }

    [Fact]
    public void Distributions_InsideTheirBounds_AndDeterministic()
    {
        var at = new Vec3d(1, 2, 3);
        foreach (var (d, max) in new[] { ("point", 0.0), ("sphere", 0.5), ("box", 0.5 * Math.Sqrt(3)) })
        {
            var s = EmState.Build(Scene(new ParticleSetComponent { Count = 2000, Distribution = d, Scale = 0.5 }, at));
            Assert.Equal(2000, s.Sets.Count);
            Assert.All(s.Sets.X, x => Assert.True((x - at).Length <= max + 1e-12, d));
        }
        var g = EmState.Build(Scene(new ParticleSetComponent { Count = 20000, Distribution = "gaussian", Scale = 0.5 }));
        double var = g.Sets.X.Average(x => x.X * x.X);
        Assert.Equal(0.25, var, 0.25 * 0.05);
        var a = EmState.Build(Scene(new ParticleSetComponent { Count = 100, Seed = 7 }));
        var b = EmState.Build(Scene(new ParticleSetComponent { Count = 100, Seed = 7 }));
        var c = EmState.Build(Scene(new ParticleSetComponent { Count = 100, Seed = 8 }));
        Assert.Equal(a.Sets.X, b.Sets.X);
        Assert.NotEqual(a.Sets.X, c.Sets.X);
    }

    /// <summary>熱運動: 各成分の分散が kT/m (マクスウェル分布)。u = γv で持つ。</summary>
    [Fact]
    public void Thermal_VelocityVarianceIsKTOverM()
    {
        var s = EmState.Build(Scene(new ParticleSetComponent { Count = 50000, Species = "proton", Velocities = "thermal", Temperature = 1e4 }));
        double expect = K.KB * 1e4 / K.ProtonMass;
        double var = s.Sets.U.Average(u => (u.X * u.X + u.Y * u.Y + u.Z * u.Z) / 3);
        Assert.Equal(expect, var, expect * 0.02);
    }

    [Fact]
    public void FasterThanLight_IsRejected_AndNearLightStoresGammaV()
    {
        var ex = Assert.Throws<ArgumentException>(() => EmState.Build(Scene(new ParticleSetComponent { Count = 1, Distribution = "point", Velocity = new Vec3d(K.C, 0, 0) })));
        Assert.Contains("エンティティ 1", ex.Message);
        var s = EmState.Build(Scene(new ParticleSetComponent { Count = 1, Distribution = "point", Velocity = new Vec3d(0.9 * K.C, 0, 0) }));
        double gamma = 1 / Math.Sqrt(1 - 0.81);
        Assert.Equal(gamma * 0.9 * K.C, s.Sets.U[0].X, 1e-6 * K.C);
        Assert.Equal(gamma, ParticleSets.Gamma(s.Sets.U[0], K.C), 12);
    }

    /// <summary>力のない粒子は v で等速に進む (光速の 0.9 倍でも、進む速さは c を超えない)。スナップショットで戻せる。</summary>
    [Fact]
    public void FreeFlight_AndSnapshotRoundTrip()
    {
        var scene = Scene(new ParticleSetComponent { Count = 1, Distribution = "point", Velocity = new Vec3d(0.9 * K.C, 0, 0) });
        scene.Settings.Gravity = Vec3d.Zero;
        using var host = new SimulationHost([new ElectromagnetismModule()]);
        host.Load(scene);
        host.StepFrames(60);
        var s = (EmState)host.State!.Modules[ElectromagnetismModule.ModuleIdValue];
        Assert.Equal(0.9 * K.C * host.Time, s.Sets.X[0].X, 1e-9 * K.C);
        var ms = new MemoryStream();
        Env3D.Simulation.Persistence.Snapshot.Save(host, ms);
        var x = s.Sets.X[0];
        host.StepFrames(10);
        ms.Position = 0;
        Env3D.Simulation.Persistence.Snapshot.Load(host, ms);
        Assert.Equal(x, ((EmState)host.State!.Modules[ElectromagnetismModule.ModuleIdValue]).Sets.X[0]);
    }
}
