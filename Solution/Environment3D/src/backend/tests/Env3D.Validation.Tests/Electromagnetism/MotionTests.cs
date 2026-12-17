using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Physics.Electromagnetism;
using Env3D.Physics.Electromagnetism.Fields;
using Env3D.Physics.Electromagnetism.Particles;
using Env3D.Simulation.Control;

namespace Env3D.Validation.Tests.Electromagnetism;

/// <summary>外部場の中の運動 (設計 07 §3, §7、S07-T03)。</summary>
public sealed class MotionTests
{
    private static readonly PhysicalConstantsDocument K = new();

    private static SceneDocument Scene(double dt, params ElectromagneticFieldComponent[] fields)
    {
        var s = new SceneDocument();
        s.Settings.Gravity = Vec3d.Zero;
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

    private static void AddParticle(SceneDocument s, Vec3d v, Vec3d at = default, string species = "proton")
    {
        var p = new EntityDocument { Id = new EntityId(1), Name = "粒子", Transform = new Transform(at, Quatd.Identity, new Vec3d(1, 1, 1)) };
        p.SetComponent(ParticleSetComponent.Name, new ParticleSetComponent { Species = species, Count = 1, Distribution = "point", Velocity = v });
        s.Entities.Add(p);
    }

    private static EmState Em(SimulationHost h) => (EmState)h.State!.Modules[ElectromagnetismModule.ModuleIdValue];

    /// <summary>V07-3: E×B ドリフトの速さ E×B/B² (1e-4)。刻みは安定条件いっぱい (周期の 1/20)。</summary>
    [Fact]
    public void V07_3_ExBDrift()
    {
        double ex = 1e3, bz = 0.1, period = 2 * Math.PI * K.ProtonMass / (K.ElementaryCharge * bz);
        var s = Scene(period / 20, new ElectromagneticFieldComponent { E = new Vec3d(ex, 0, 0), B = new Vec3d(0, 0, bz) });
        AddParticle(s, Vec3d.Zero);
        using var h = new SimulationHost([new ElectromagnetismModule()]);
        h.Load(s);
        h.StepFrames(20 * 100);   // 100 周期 (同じ回転の位相で比べる)
        var x = Em(h).Sets.X[0];
        var drift = new Vec3d(0, -ex / bz, 0);   // E×B/B² = (E/B)(x̂ × ẑ) = −(E/B) ŷ
        Assert.True((x / h.Time - drift).Length < 1e-4 * drift.Length, $"{x / h.Time}");
        Assert.True(Math.Abs(x.Z) < 1e-12);
    }

    /// <summary>
    /// V07-6: 磁気ミラー。中央から出た粒子は sin²α &gt; B_min/B_max なら跳ね返り、それより小さければ抜ける。
    /// 磁気モーメント μ = p⊥²/(2mB) はほぼ一定 (1%)。ラーモア半径 (約 2 mm) は磁場の変わる長さ (0.3 m) より十分小さい (断熱)。
    /// </summary>
    [Theory]
    [InlineData(-5.0, false)]
    [InlineData(5.0, true)]
    public void V07_6_MagneticMirror(double offsetDeg, bool reflects)
    {
        var mirror = new ElectromagneticFieldComponent { Kind = "mirror", Radius = 0.3, Length = 1, Current = 87600 };
        var fieldOnly = Scene(1, mirror);
        var f = ExternalFields.Build(fieldOnly);
        double bMin = B(f, Vec3d.Zero).Length, bMax = 0;
        for (int k = 0; k <= 2000; k++) bMax = Math.Max(bMax, B(f, new Vec3d(0, -1 + k * 0.001, 0)).Length);
        double alphaC = Math.Asin(Math.Sqrt(bMin / bMax)), alpha = alphaC + offsetDeg * Math.PI / 180;
        double v = 2e4, period = 2 * Math.PI * K.ProtonMass / (K.ElementaryCharge * bMax);
        var s = Scene(period / 40, mirror);
        AddParticle(s, new Vec3d(v * Math.Sin(alpha), v * Math.Cos(alpha), 0));
        using var h = new SimulationHost([new ElectromagnetismModule()]);
        h.Load(s);
        double mu0 = Mu(Em(h), f), muMin = mu0, muMax = mu0;
        bool reflected = false, escaped = false;
        for (int k = 0; k < 200000 && !reflected && !escaped; k++)
        {
            h.StepFrames(1);
            var em = Em(h);
            if (em.Sets.U[0].Y < 0) reflected = true;
            if (em.Sets.X[0].Y > 0.7) escaped = true;
            if (Math.Abs(em.Sets.X[0].Y) < 0.45) { double mu = Mu(em, f); muMin = Math.Min(muMin, mu); muMax = Math.Max(muMax, mu); }
        }
        Assert.True(reflected || escaped, "どちらにもならなかった");
        Assert.Equal(reflects, reflected);
        Assert.True((muMax - muMin) / mu0 < 0.01, $"μ の変化 {(muMax - muMin) / mu0}");
    }

    private static Vec3d B(ExternalFields f, Vec3d x) { f.Evaluate(x, 0, out _, out var b); return b; }

    private static double Mu(EmState s, ExternalFields f)
    {
        var b = B(f, s.Sets.X[0]); var bh = b / b.Length;
        var u = s.Sets.U[0];
        var perp = u - Vec3d.Dot(u, bh) * bh;
        return perp.LengthSquared / b.Length;   // 2m で割らない比 (一定かを見るだけ)
    }

    private static (SimulationHost H, BodiesState B) ChargedBall(ElectromagneticFieldComponent field, Vec3d v, double charge, double dt)
    {
        var s = Scene(dt, field);
        var ball = new EntityDocument { Id = new EntityId(1), Name = "球" };
        ball.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 0.1 });
        ball.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Density = 1000 });
        ball.SetComponent(BodyComponent.Name, new BodyComponent { Kind = "rigid", Velocity = v });
        ball.SetComponent(ChargeComponent.Name, new ChargeComponent { Value = charge });
        s.Entities.Add(ball);
        var h = new SimulationHost([new BodiesModule(), new ElectromagnetismModule()]);
        h.Load(s);
        return (h, (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue]);
    }

    /// <summary>電荷を持つ剛体も外部の磁場で円運動する (半径 mv/(qB)、1%)。</summary>
    [Fact]
    public void ChargedRigidBody_GyratesInMagneticField()
    {
        var (h, b) = ChargedBall(new ElectromagneticFieldComponent { B = new Vec3d(0, 0, 1) }, new Vec3d(1, 0, 0), 10, 1e-3);
        using var _h = h;
        double m = b.Mass[0], r = m * 1 / (10 * 1), period = 2 * Math.PI * m / 10;
        var c = new Vec3d(0, -r, 0);   // 正電荷は +z まわりに時計回り: x 向きに動くと −y へ曲がる
        int steps = (int)(period / 1e-3);
        double maxDev = 0;
        for (int k = 0; k < steps; k += 50)
        {
            h.StepFrames(50);
            var p = ((BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue]).Position[0];
            maxDev = Math.Max(maxDev, Math.Abs((p - c).Length - r));
        }
        Assert.True(maxDev < 0.01 * r, $"半径のずれ {maxDev / r}");
    }

    /// <summary>電場がした仕事は外からの仕事に数えられ、エネルギーの収支は保たれる。</summary>
    [Fact]
    public void ChargedRigidBody_ElectricWorkIsBalanced()
    {
        var (h, _) = ChargedBall(new ElectromagneticFieldComponent { E = new Vec3d(3, 0, 0) }, new Vec3d(0, 1, 0), 2, 1e-3);
        using var _h = h;
        h.StepFrames(1000);
        var b = (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue];
        double a = 6 / b.Mass[0], t = h.Time;
        Assert.Equal(0.5 * a * t * t, b.Position[0].X, 1e-9);
        double ke = 0.5 * b.Mass[0] * b.Velocity[0].LengthSquared;
        Assert.Equal(ke - 0.5 * b.Mass[0], b.ExternalWork, 1e-9);   // 増えた運動エネルギー = 電場の仕事
    }
}
