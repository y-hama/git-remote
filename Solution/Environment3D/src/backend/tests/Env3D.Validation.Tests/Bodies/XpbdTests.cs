using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Simulation.Control;

namespace Env3D.Validation.Tests.Bodies;

/// <summary>S05-T03: XPBD の骨組み (V05-1 自由落下、V05-9 決定性)。</summary>
public sealed class XpbdTests
{
    internal static SceneDocument Scene(params (Vec3d Pos, Vec3d Vel, Vec3d Omega, string Kind)[] bodies)
    {
        var s = new SceneDocument();
        s.Settings.BaseDt = 1.0 / 240;
        long id = 1;
        foreach (var b in bodies)
        {
            var e = new EntityDocument { Id = new EntityId(id++), Name = $"物体{id}", Transform = new Transform(b.Pos, Quatd.Identity, new Vec3d(1, 1, 1)) };
            e.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = b.Kind, Radius = 0.3, HalfHeight = 0.4, HalfExtents = new Vec3d(0.2, 0.5, 0.8) });
            e.SetComponent(BodyComponent.Name, new BodyComponent { Velocity = b.Vel, AngularVelocity = b.Omega });
            s.Entities.Add(e);
        }
        return s;
    }

    internal static BodiesState Bodies(SimulationHost h) => (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue];

    [Fact]
    public void V05_1_FreeFall_MatchesClosedForm()
    {
        using var h = new SimulationHost([new BodiesModule()]);
        var v0 = new Vec3d(1.5, 2, -0.5);
        h.Load(Scene((new Vec3d(0, 10, 0), v0, Vec3d.Zero, "sphere")));
        h.StepFrames(480);   // 2 秒
        double t = h.Time;
        var g = new SceneSettings().Gravity;
        var expect = new Vec3d(0, 10, 0) + t * v0 + (0.5 * t * t) * g;
        var p = Bodies(h).Position[0];
        Assert.True((p - expect).Length <= 1e-9 * expect.Length, $"{p} / {expect}");
        Assert.True((Bodies(h).Velocity[0] - (v0 + t * g)).Length <= 1e-9 * (v0 + t * g).Length);
    }

    [Fact]
    public void FreeRotation_KeepsAngularMomentumAndEnergy()
    {
        // 非対称な箱の安定な軸 (慣性最大の軸) まわりの回転に揺らぎを与えても、角運動量の大きさとエネルギーがほぼ保たれる
        using var h = new SimulationHost([new BodiesModule()]);
        var sc = Scene((Vec3d.Zero, Vec3d.Zero, new Vec3d(0.1, 0.2, 5), "box"));
        sc.Settings.Gravity = Vec3d.Zero;
        h.Load(sc);
        var b = Bodies(h);
        (double L, double E) Measure()
        {
            var q = b.Rotation[0];
            var wl = q.Conjugate.Rotate(b.AngularVelocity[0]);
            var inv = b.InvInertia[0];
            var Lv = new Vec3d(wl.X / inv.X, wl.Y / inv.Y, wl.Z / inv.Z);
            return (Lv.Length, 0.5 * Vec3d.Dot(wl, Lv));
        }
        var (l0, e0) = Measure();
        h.StepFrames(240);
        var (l1, e1) = Measure();
        Assert.Equal(l0, l1, 1e-2 * l0);
        Assert.Equal(e0, e1, 1e-2 * e0);
    }

    [Fact]
    public void V05_9_SameInput_BitwiseSameResult()
    {
        double[] Run()
        {
            using var h = new SimulationHost([new BodiesModule()]);
            h.Load(Scene((new Vec3d(0, 3, 0), new Vec3d(1, 0, 0), new Vec3d(1, 2, 3), "box"), (new Vec3d(2, 1, 0), Vec3d.Zero, new Vec3d(0, 5, 0), "capsule")));
            h.StepFrames(300);
            var b = Bodies(h);
            return [.. b.Position.SelectMany(p => new[] { p.X, p.Y, p.Z }), .. b.Rotation.SelectMany(q => new[] { q.X, q.Y, q.Z, q.W })];
        }
        Assert.Equal(Run(), Run());
    }

    [Fact]
    public void StableDt_LimitsFastBodies()
    {
        using var h = new SimulationHost([new BodiesModule()]);
        h.Load(Scene((Vec3d.Zero, new Vec3d(1000, 0, 0), Vec3d.Zero, "sphere")));
        h.StepFrames(1);
        // 半径 0.3 の球が 1000 m/s: 1 サブステップで 0.15 m 以下 → dt ≤ 20·0.15/1000
        Assert.True(h.Time <= 20 * 0.15 / 1000 + 1e-15, h.Time.ToString());
    }
}
