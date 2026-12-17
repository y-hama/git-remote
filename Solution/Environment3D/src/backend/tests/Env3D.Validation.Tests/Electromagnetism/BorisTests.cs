using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Electromagnetism;
using Env3D.Physics.Electromagnetism.Fields;
using Env3D.Physics.Electromagnetism.Particles;
using Env3D.Simulation.Control;

namespace Env3D.Validation.Tests.Electromagnetism;

/// <summary>相対論的ボリス法 (設計 07 §4, §5、S07-T02)。</summary>
public sealed class BorisTests
{
    private static readonly PhysicalConstantsDocument K = new();
    private static double C => K.C;

    /// <summary>1 個の粒子と一様な場のシーン (重力なし)。</summary>
    private static (SimulationHost H, EmState S) Single(string species, Vec3d v, Vec3d e, Vec3d b, double dt)
    {
        var scene = new SceneDocument();
        scene.Settings.Gravity = Vec3d.Zero;
        scene.Settings.BaseDt = dt;
        var p = new EntityDocument { Id = new EntityId(1), Name = "粒子" };
        p.SetComponent(ParticleSetComponent.Name, new ParticleSetComponent { Species = species, Count = 1, Distribution = "point", Velocity = v });
        scene.Entities.Add(p);
        var f = new EntityDocument { Id = new EntityId(2), Name = "場" };
        f.SetComponent(ElectromagneticFieldComponent.Name, new ElectromagneticFieldComponent { E = e, B = b });
        scene.Entities.Add(f);
        var h = new SimulationHost([new ElectromagnetismModule()]);
        h.Load(scene);
        return (h, (EmState)h.State!.Modules[ElectromagnetismModule.ModuleIdValue]);
    }

    private static EmState Now(SimulationHost h) => (EmState)h.State!.Modules[ElectromagnetismModule.ModuleIdValue];

    /// <summary>V07-1: サイクロトロン運動。周波数 qB/(γm)、半径 γmv/(qB) (相対誤差 1e-6)。v = 0.9c でも。</summary>
    [Theory]
    [InlineData(0.01)]
    [InlineData(0.9)]
    public void V07_1_Cyclotron(double beta)
    {
        double bz = 1e-3, v = beta * C, gamma = 1 / Math.Sqrt(1 - beta * beta);
        double omega = K.ElementaryCharge * bz / (gamma * K.ElectronMass);
        double period = 2 * Math.PI / omega, radius = gamma * K.ElectronMass * v / (K.ElementaryCharge * bz);
        const int n = 10000;
        var (h, _) = Single("electron", new Vec3d(v, 0, 0), Vec3d.Zero, new Vec3d(0, 0, bz), period / n);
        using var _h = h;
        double minX = double.MaxValue, maxX = double.MinValue, minY = double.MaxValue, maxY = double.MinValue;
        // 1/4 周期ごとに速度の向きが 90° 回る (電子は −e なので +z まわりに反時計回り)
        for (int k = 1; k <= 4; k++)
        {
            for (int i = 0; i < n / 4; i++)
            {
                h.StepFrames(1);
                var x = Now(h).Sets.X[0];
                minX = Math.Min(minX, x.X); maxX = Math.Max(maxX, x.X); minY = Math.Min(minY, x.Y); maxY = Math.Max(maxY, x.Y);
            }
            var u = Now(h).Sets.U[0];
            double angle = Math.Atan2(u.Y, u.X), expect = Math.IEEERemainder(k * Math.PI / 2, 2 * Math.PI);
            Assert.True(Math.Abs(Math.IEEERemainder(angle - expect, 2 * Math.PI)) < 2 * Math.PI * 1e-6, $"{k}: {angle} vs {expect}");
        }
        Assert.Equal(1, 0.5 * (maxX - minX) / radius, 1e-6);
        Assert.Equal(1, 0.5 * (maxY - minY) / radius, 1e-6);
        Assert.Equal(0, Now(h).Sets.X[0].Length / radius, 1e-6);   // 1 周で戻る
    }

    /// <summary>V07-2: 磁場だけなら 1 万周しても運動エネルギーの相対誤差 &lt; 1e-12。</summary>
    [Fact]
    public void V07_2_EnergyConservedInMagneticField()
    {
        double bz = 1e-3, v = 0.5 * C, gamma = 1 / Math.Sqrt(0.75);
        double period = 2 * Math.PI * gamma * K.ProtonMass / (K.ElementaryCharge * bz);
        var (h, s) = Single("proton", new Vec3d(v, 0, 0.3 * v), Vec3d.Zero, new Vec3d(0, 0, bz), period / 20);
        using var _h = h;
        var e0 = (ParticleSets.Gamma(s.Sets.U[0], C) - 1) * K.ProtonMass * C * C;
        h.StepFrames(20 * 10000);
        var e1 = (ParticleSets.Gamma(Now(h).Sets.U[0], C) - 1) * K.ProtonMass * C * C;
        Assert.True(Math.Abs(e1 / e0 - 1) < 1e-12, $"{e1 / e0 - 1}");
    }

    /// <summary>V07-4: 一様電場中の加速は双曲線運動 x(t) = (c²/a)(√(1 + (at/c)²) − 1) (1e-8)。速さは c を超えない。</summary>
    [Fact]
    public void V07_4_HyperbolicMotion()
    {
        double ex = 1e6, a = K.ElementaryCharge * ex / K.ProtonMass, tEnd = 3 * C / a;   // 最後に at/c = 3 (γ ≈ 3.16)
        const int n = 100000;
        var (h, _) = Single("proton", Vec3d.Zero, new Vec3d(ex, 0, 0), Vec3d.Zero, tEnd / n);
        using var _h = h;
        for (int k = 0; k < 10; k++)
        {
            h.StepFrames(n / 10);
            double t = h.Time, x = Now(h).Sets.X[0].X;
            double expect = C * C / a * (Math.Sqrt(1 + Math.Pow(a * t / C, 2)) - 1);
            Assert.True(Math.Abs(x / expect - 1) < 1e-8, $"t={t}: {x / expect - 1}");
            var u = Now(h).Sets.U[0];
            Assert.True(u.Length / ParticleSets.Gamma(u, C) < C);
            Assert.Equal(a * t, u.X, a * t * 1e-11);   // u は時間に比例 (p = qEt。差は丸めの積み重ね)
        }
    }

    /// <summary>V07-8: v ≪ c ではニュートン力学 (等加速度 x = at²/2、サイクロトロン ω = qB/m) と一致 (1e-10)。</summary>
    [Fact]
    public void V07_8_NewtonianLimit()
    {
        double ex = 1e-8, a = K.ElementaryCharge * ex / K.ProtonMass;   // a ≈ 0.96 m/s²
        var (h, _) = Single("proton", Vec3d.Zero, new Vec3d(ex, 0, 0), Vec3d.Zero, 1e-3);
        using (h)
        {
            h.StepFrames(1000);
            Assert.Equal(1, Now(h).Sets.X[0].X / (0.5 * a * h.Time * h.Time), 1e-10);
        }
        double bz = 1e-6, omega = K.ElementaryCharge * bz / K.ProtonMass;   // ω ≈ 96 rad/s、v = 1 m/s
        var (g, _) = Single("proton", new Vec3d(1, 0, 0), Vec3d.Zero, new Vec3d(0, 0, bz), 2 * Math.PI / omega / 1000);
        using (g)
        {
            g.StepFrames(250);
            var u = Now(g).Sets.U[0];
            Assert.Equal(-Math.PI / 2, Math.Atan2(u.Y, u.X), 1e-10);   // 陽子は +z まわりに時計回り
        }
    }

    /// <summary>刻みはサイクロトロン周期の 1/20 以下に抑えられる。</summary>
    [Fact]
    public void MaxStableDt_IsTwentiethOfCyclotronPeriod()
    {
        double bz = 1e-3, period = 2 * Math.PI * K.ElectronMass / (K.ElementaryCharge * bz);
        var (h, s) = Single("electron", Vec3d.Zero, Vec3d.Zero, new Vec3d(0, 0, bz), 1);
        using var _h = h;
        Assert.Equal(period / 20, new EmStepper(Vec3d.Zero).MaxStableDt(s), period * 1e-12);
    }
}
