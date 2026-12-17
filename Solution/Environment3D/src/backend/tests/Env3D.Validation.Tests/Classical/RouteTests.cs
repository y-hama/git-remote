using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;
using Env3D.Validation.Tests.Bodies;

namespace Env3D.Validation.Tests.Classical;

/// <summary>経路の切り替え (設計 06 §2、V06-8)。</summary>
public sealed class RouteTests
{
    private static EntityDocument Ent(long id, Vec3d pos, params (string, object)[] comps)
    {
        var e = new EntityDocument { Id = new EntityId(id), Name = $"e{id}", Transform = new Transform(pos, Quatd.Identity, new Vec3d(1, 1, 1)) };
        foreach (var (n, v) in comps) e.SetComponent(n, v);
        return e;
    }

    private static SceneDocument Bounce(string route)
    {
        var s = new SceneDocument();
        s.Settings.BaseDt = 1.0 / 240;
        s.Settings.IntegrationRoute = route;
        s.Entities.Add(Ent(1, Vec3d.Zero, (CommonComponents.Shape, new ShapeComponent { Kind = "plane" }),
            (CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Fixed = true, Restitution = 0.8 })));
        s.Entities.Add(Ent(2, new Vec3d(0, 2, 0), (CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.2, 0.1, 0.15) }),
            (CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Restitution = 0.8 }),
            (BodyComponent.Name, new BodyComponent { Kind = "rigid", Velocity = new Vec3d(1, 2, 0), AngularVelocity = new Vec3d(0.3, 2, 0.5) })));
        return s;
    }

    /// <summary>
    /// V06-8: 宙を飛ぶ剛体が床に当たって経路 A (接触系) に、跳ねて経路 B (保存系) に戻る。その間エネルギーの収支が保たれる (1e-3)。
    /// </summary>
    [Fact]
    public void V06_8_FlyBounceFly_EnergyBalanced()
    {
        var h = new SimulationHost([new BodiesModule()]);
        var m = new InvariantMonitor(h, new DiagnosticsHub());
        h.Load(Bounce("auto"));
        using var _ = h;
        var seq = new List<bool>();
        for (int f = 0; f < 600; f++)
        {
            h.StepFrames(1);
            bool c = XpbdTests.Bodies(h).Conservative[0];
            if (seq.Count == 0 || seq[^1] != c) seq.Add(c);
        }
        // 保存系 → 接触系 → 保存系 (の順を含む)
        int bToA = seq.FindIndex(c => !c);
        Assert.True(seq[0], "最初は宙にいるので保存系のはず");
        Assert.True(bToA > 0 && seq.Skip(bToA).Any(c => c), $"経路の移り変わり: {string.Join(" → ", seq.Select(c => c ? "B" : "A"))}");
        var t = m.Tracks.Single(x => x.Invariant.Key == "deformable.energyBalance");
        Assert.True(t.MaxError < 1e-3, $"エネルギーの収支の誤差 {t.MaxError:E2}");
    }

    /// <summary>保存系の自由な剛体は放物線を厳密に描き、回転エネルギーと角運動量 (世界系) を保つ。</summary>
    [Fact]
    public void Conservative_FreeFlightExact()
    {
        var s = Bounce("conservative");
        s.Entities.RemoveAt(0);   // 床なし
        var h = new SimulationHost([new BodiesModule()]);
        h.Load(s);
        using var _ = h;
        var b = XpbdTests.Bodies(h);
        Vec3d L(BodiesState st)
        {
            var q = st.Rotation[0]; var inv = st.InvInertia[0];
            var wl = q.Conjugate.Rotate(st.AngularVelocity[0]);
            return q.Rotate(new Vec3d(wl.X / inv.X, wl.Y / inv.Y, wl.Z / inv.Z));
        }
        var l0 = L(b); var x0 = b.Position[0]; var v0 = b.Velocity[0];
        h.StepFrames(240);
        b = XpbdTests.Bodies(h);
        double t = 1.0, g = 9.80665;
        var expect = x0 + t * v0 + new Vec3d(0, -0.5 * g * t * t, 0);
        Assert.True((b.Position[0] - expect).Length < 1e-10, $"位置の差 {(b.Position[0] - expect).Length:E2}");
        Assert.True((L(b) - l0).Length / l0.Length < 1e-10, $"角運動量の差 {(L(b) - l0).Length / l0.Length:E2}");
    }
}
