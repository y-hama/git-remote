using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Physics.Electromagnetism;
using Env3D.Physics.Electromagnetism.Fields;
using Env3D.Physics.Electromagnetism.Particles;
using Env3D.Simulation.Control;
using Env3D.Simulation.Modules;

namespace Env3D.Validation.Tests.Electromagnetism;

/// <summary>監視・近似・物理量 (設計 07 §5, §6、S07-T05)。</summary>
public sealed class EmMonitoringTests
{
    private static readonly PhysicalConstantsDocument K = new();

    private static SceneDocument Scene(double dt, Vec3d gravity = default, params ElectromagneticFieldComponent[] fields)
    {
        var s = new SceneDocument();
        s.Settings.Gravity = gravity;
        s.Settings.BaseDt = dt;
        int id = 100;
        foreach (var f in fields)
        {
            var e = new EntityDocument { Id = new EntityId(id++), Name = "場" };
            e.SetComponent(ElectromagneticFieldComponent.Name, f);
            s.Entities.Add(e);
        }
        return s;
    }

    private static void Add(SceneDocument s, long id, ParticleSetComponent p, Vec3d at = default)
    {
        var e = new EntityDocument { Id = new EntityId(id), Name = $"粒子 {id}", Transform = new Transform(at, Quatd.Identity, new Vec3d(1, 1, 1)) };
        e.SetComponent(ParticleSetComponent.Name, p);
        s.Entities.Add(e);
    }

    private static EmState Em(SimulationHost h) => (EmState)h.State!.Modules[ElectromagnetismModule.ModuleIdValue];
    private static IInvariant Inv(SimulationHost h, string key) =>
        new ElectromagnetismModule().Invariants(Em(h)).Single(i => i.Key == key);

    /// <summary>電場・磁場・重力の中の粒子: 運動エネルギー − 外からの場の仕事 が保たれる (収支)。</summary>
    [Fact]
    public void Energy_BalancesFieldWork()
    {
        double bz = 1e-3, period = 2 * Math.PI * K.ProtonMass / (K.ElementaryCharge * bz);
        var s = Scene(period / 50, new Vec3d(0, -9.8, 0), new ElectromagneticFieldComponent { E = new Vec3d(3, 0, 1), B = new Vec3d(0, 0, bz) });
        Add(s, 1, new ParticleSetComponent { Species = "proton", Count = 20, Velocities = "thermal", Temperature = 1e4, Interacting = false });
        using var h = new SimulationHost([new ElectromagnetismModule()]);
        h.Load(s);
        var inv = Inv(h, "em.energy");
        Assert.Equal(InvariantKind.Balance, inv.Kind);
        double e0 = inv.Evaluate(Em(h)), scale = inv.Scale(Em(h));
        h.StepFrames(5000);
        Assert.True(Em(h).FieldWork != 0);
        Assert.True(Math.Abs(inv.Evaluate(Em(h)) - e0) < 1e-6 * Math.Max(scale, Math.Abs(Em(h).FieldWork)), $"{(inv.Evaluate(Em(h)) - e0) / scale}");
    }

    /// <summary>外からの場がなければ、運動エネルギー + 静電エネルギーが保存量 (電子の雲のクーロン爆発)。全電荷も監視する。</summary>
    [Fact]
    public void Energy_ConservedForIsolatedPlasma_AndChargeMonitored()
    {
        var s = Scene(2e-9);
        Add(s, 1, new ParticleSetComponent { Species = "electron", Count = 60, Scale = 1e-3, Seed = 3 });
        using var h = new SimulationHost([new ElectromagnetismModule()]);
        h.Load(s);
        var inv = Inv(h, "em.energy");
        Assert.Equal(InvariantKind.Conserved, inv.Kind);
        Assert.Equal(-60 * K.ElementaryCharge, Inv(h, "em.charge").Evaluate(Em(h)), 1e-30);
        double e0 = inv.Evaluate(Em(h));
        Assert.True(EmMonitoring.CoulombEnergy(Em(h)) != 0);
        h.StepFrames(200);
        Assert.True(Math.Abs(inv.Evaluate(Em(h)) / e0 - 1) < 1e-4, $"{inv.Evaluate(Em(h)) / e0 - 1}");
    }

    /// <summary>放射の見積もり: サイクロトロン運動の電子は P = q²γ⁴v²ω²/(6πε0c³) で失う (相対論的なラーモアの式)。範囲を超えれば近似の警告。</summary>
    [Fact]
    public void Radiation_EstimateMatchesLarmor_AndWarns()
    {
        double bz = 1, beta = 0.5, gamma = 1 / Math.Sqrt(1 - beta * beta), v = beta * K.C;
        double omega = K.ElementaryCharge * bz / (gamma * K.ElectronMass);
        var s = Scene(2 * Math.PI / omega / 200, default, new ElectromagneticFieldComponent { B = new Vec3d(0, 0, bz) });
        Add(s, 1, new ParticleSetComponent { Species = "electron", Count = 1, Distribution = "point", Velocity = new Vec3d(v, 0, 0) });
        using var h = new SimulationHost([new ElectromagnetismModule()]);
        h.Load(s);
        h.StepFrames(2000);
        double power = K.ElementaryCharge * K.ElementaryCharge * Math.Pow(gamma, 4) * v * v * omega * omega / (6 * Math.PI * K.Epsilon0 * Math.Pow(K.C, 3));
        Assert.Equal(1, Em(h).Radiated / (power * h.Time), 1e-3);
        var approx = new ElectromagnetismModule().Approximations.Single(a => a.Key == "em.noRadiationReaction");
        Assert.True(approx.InUse!(Em(h)));
        // 1 T で光速の半分の電子: 10 周で失う量は運動エネルギーの ~2e-10 → 範囲内。見積もりが運動エネルギーの 2e-6 倍なら範囲外
        Assert.True(approx.Check!(Em(h)).InRange);
        Em(h).Radiated = 2e-6 * EmMonitoring.KineticEnergy(Em(h));
        var r = approx.Check!(Em(h));
        Assert.False(r.InRange);
        Assert.Contains(new EntityId(1), r.Entities!);
    }

    /// <summary>静電近似: 場を作る粒子が v/c ≥ 0.1 なら範囲外。試験粒子・軟化・木の近似は使っているときだけ一覧に載る。</summary>
    [Fact]
    public void Approximations_ElectrostaticAndInUse()
    {
        var s = Scene(1e-12);
        Add(s, 1, new ParticleSetComponent { Species = "proton", Count = 2, Scale = 1e-3, Velocity = new Vec3d(0.2 * K.C, 0, 0) });
        Add(s, 2, new ParticleSetComponent { Species = "electron", Count = 3, Scale = 1e-3, Interacting = false });
        using var h = new SimulationHost([new ElectromagnetismModule()]);
        h.Load(s);
        var all = new ElectromagnetismModule().Approximations.ToDictionary(a => a.Key);
        var r = all["em.electrostatic"].Check!(Em(h));
        Assert.False(r.InRange);
        Assert.Equal([new EntityId(1)], r.Entities!);
        Assert.True(all["em.testParticles"].InUse!(Em(h)));
        Assert.False(all["em.softening"].InUse!(Em(h)));
        Assert.False(all["em.barnesHut"].InUse!(Em(h)));
        Assert.False(all["em.bodyCoupling"].InUse!(Em(h)));
    }

    /// <summary>剛体の点電荷近似: 電荷を持つ物体どうしが大きさの 10 倍より近いと範囲外。</summary>
    [Fact]
    public void PointCharge_WarnsWhenBodiesAreClose()
    {
        var s = Scene(1e-3);
        foreach (var (id, x) in new[] { (1L, -0.3), (2L, 0.3) })
        {
            var e = new EntityDocument { Id = new EntityId(id), Name = "球", Transform = new Transform(new Vec3d(x, 0, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
            e.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 0.1 });
            e.SetComponent(BodyComponent.Name, new BodyComponent { Kind = "rigid" });
            e.SetComponent(ChargeComponent.Name, new ChargeComponent { Value = 1e-9 });
            s.Entities.Add(e);
        }
        using var h = new SimulationHost([new BodiesModule(), new ElectromagnetismModule()]);
        h.Load(s);
        var b = (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue];
        var a = new BodiesModule().Approximations.Single(x => x.Key == "em.pointCharge");
        Assert.True(a.InUse!(b));
        Assert.False(a.Check!(b).InRange);
    }

    /// <summary>粒子ごとの速さと γ − 1 を色分けの量として出す。</summary>
    [Fact]
    public void ParticleQuantities()
    {
        var s = Scene(1e-9);
        Add(s, 1, new ParticleSetComponent { Species = "electron", Count = 1, Distribution = "point", Velocity = new Vec3d(0.6 * K.C, 0, 0), Interacting = false });
        using var h = new SimulationHost([new ElectromagnetismModule()]);
        h.Load(s);
        var e = Em(h);
        Assert.Contains(e.Quantities, q => q.Key == "speed");
        double[]? speed = null, g = null;
        e.ReadParticleQuantity("speed", (_, v) => speed = v);
        e.ReadParticleQuantity("em.gammaMinusOne", (_, v) => g = v);
        Assert.Equal(0.6 * K.C, speed![0], 1e-6 * K.C);
        Assert.Equal(0.25, g![0], 1e-12);
    }
}
