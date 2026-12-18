using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Physics.Electromagnetism;
using Env3D.Physics.Electromagnetism.Particles;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;
using Xunit.Abstractions;

namespace Env3D.Validation.Tests.Coupling;

/// <summary>
/// S13-T08: モジュールをまたぐ連成 (電荷を持つ剛体 ↔ 荷電粒子)。どちらのモジュールもステップの初めの電荷の写しを読み、
/// 必要な時刻へ速度で外挿する。作用・反作用のずれと全体のエネルギーの誤差は刻みの 2 乗で小さくなる。
/// </summary>
public sealed class ChargeCouplingTests(ITestOutputHelper output)
{
    private static readonly PhysicalConstantsDocument K = new();

    private static SceneDocument BodyAndParticle(double dt)
    {
        var s = new SceneDocument();
        s.Settings.Gravity = Vec3d.Zero;
        s.Settings.BaseDt = dt;
        var ball = new EntityDocument { Id = new EntityId(1), Name = "球" };
        ball.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 0.05 });
        ball.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Density = 1000 });
        ball.SetComponent(BodyComponent.Name, new BodyComponent { Kind = "rigid" });
        ball.SetComponent(ChargeComponent.Name, new ChargeComponent { Value = 1e-6 });
        s.Entities.Add(ball);
        var p = new EntityDocument { Id = new EntityId(2), Name = "粒子", Transform = new Transform(new Vec3d(0.3, 0, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        p.SetComponent(ParticleSetComponent.Name, new ParticleSetComponent
        { Species = "custom", Mass = 1e-3, ChargeNumber = 1e-6 / K.ElementaryCharge, Count = 1, Distribution = "point", Velocity = new Vec3d(-1, 0.5, 0) });
        s.Entities.Add(p);
        return s;
    }

    private (double Momentum, double Energy) Run(double dt, double time)
    {
        using var h = new SimulationHost([new BodiesModule(), new ElectromagnetismModule()]);
        var mon = new InvariantMonitor(h, new DiagnosticsHub());
        h.Load(BodyAndParticle(dt));
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        h.StepFrames((int)Math.Round(time / dt));
        var b = (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue];
        var em = (EmState)h.State!.Modules[ElectromagnetismModule.ModuleIdValue];
        var p0 = 1e-3 * new Vec3d(-1, 0.5, 0);
        var p1 = b.Mass[0] * b.Velocity[0] + 1e-3 * em.Sets.U[0];
        mon.Check(h);
        var sys = mon.Tracks.Single(t => t.Invariant.Key == "system.energyBalance");
        Assert.True(sys.Applicable);
        output.WriteLine($"dt={dt}: momentum {(p1 - p0).Length / p0.Length:E3}, energy {sys.LastError:E3}, x={em.Sets.X[0]}");
        return ((p1 - p0).Length / p0.Length, sys.LastError);
    }

    /// <summary>全体の運動量とエネルギーの誤差は小さく、刻みを半分にすると 1/4 程度になる (2 次の精度)。</summary>
    [Fact]
    public void BodyAndParticle_ConserveMomentumAndEnergy_SecondOrder()
    {
        var a = Run(2e-4, 0.4);
        var b = Run(1e-4, 0.4);
        Assert.True(a.Momentum < 1e-4 && a.Energy < 1e-4, $"{a}");
        Assert.True(b.Momentum < a.Momentum / 3 && b.Energy < a.Energy / 3, $"{a} {b}");
    }
}
