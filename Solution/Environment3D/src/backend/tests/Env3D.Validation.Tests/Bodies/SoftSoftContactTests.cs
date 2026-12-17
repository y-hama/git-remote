using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;

namespace Env3D.Validation.Tests.Bodies;

/// <summary>S05-T10: 変形体どうしの接触 (正面衝突の運動量、互いのめり込み、積み重ね)。</summary>
public sealed class SoftSoftContactTests
{
    private static int _id = 100;

    private static EntityDocument Ball(Vec3d pos, Vec3d vel, double r = 0.2, double e = 1e5, double damping = 5, bool box = false)
    {
        var x = new EntityDocument { Id = new EntityId(++_id), Name = $"b{_id}", Transform = new Transform(pos, Quatd.Identity, new Vec3d(1, 1, 1)) };
        x.SetComponent(CommonComponents.Shape, box
            ? new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(r, r, r) }
            : new ShapeComponent { Kind = "sphere", Radius = r });
        x.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { YoungModulus = e, PoissonRatio = 0.4, Density = 1000 });
        x.SetComponent(BodyComponent.Name, new BodyComponent { Kind = "deformable", Resolution = 6, Damping = damping, Velocity = vel });
        return x;
    }

    private static Vec3d Center(SoftBodies s, int body)
    {
        var b = s.Bodies[body];
        var c = Vec3d.Zero;
        for (int i = b.NodeStart; i < b.NodeStart + b.NodeCount; i++) c += s.X[i];
        return c * (1.0 / b.NodeCount);
    }

    [Fact]
    public void HeadOn_ConservesMomentum_AndBounces()
    {
        var s = new SceneDocument();
        s.Settings.BaseDt = 1.0 / 240;
        s.Settings.Gravity = Vec3d.Zero;
        s.Entities.Add(Ball(new Vec3d(-0.4, 0, 0), new Vec3d(2, 0, 0)));
        s.Entities.Add(Ball(new Vec3d(0.4, 0.05, 0), new Vec3d(-1, 0, 0), r: 0.15));
        using var h = new SimulationHost([new BodiesModule()]);
        var mon = new InvariantMonitor(h, new DiagnosticsHub());
        h.Load(s);
        var soft = XpbdTests.Bodies(h).Soft;
        double minGap = double.PositiveInfinity;
        for (int k = 0; k < 120; k++)
        {
            h.StepFrames(1);
            minGap = Math.Min(minGap, (Center(soft, 1) - Center(soft, 0)).Length - 0.35);
        }
        var mom = mon.Tracks.Single(t => t.Invariant.Key == "deformable.momentum");
        Assert.True(mom.Applicable);
        Assert.True(mom.MaxError < 0.01, $"運動量の誤差 {mom.MaxError}");
        // 互いにすり抜けず (中心の距離が半径の和から大きく縮まない)、跳ね返って離れていく
        Assert.True(minGap > -0.1, $"めり込みすぎ ({minGap})");
        Assert.True(Center(soft, 1).X > Center(soft, 0).X + 0.35, "すり抜けた");
        var b = XpbdTests.Bodies(h);
        double v0 = soft.V.Skip(soft.Bodies[0].NodeStart).Take(soft.Bodies[0].NodeCount).Average(v => v.X);
        double v1 = soft.V.Skip(soft.Bodies[1].NodeStart).Take(soft.Bodies[1].NodeCount).Average(v => v.X);
        Assert.True(v1 > v0, $"離れていない ({v0}, {v1})");
        _ = b;
    }

    /// <summary>柔らかい立方体を 2 段に積むと、互いにめり込まず安定して止まる (球を球に載せるのは不安定なつり合いなので箱で調べる)。</summary>
    [Fact]
    public void StackedBlocks_RestStably()
    {
        var s = new SceneDocument();
        s.Settings.BaseDt = 1.0 / 240;
        var g = new EntityDocument { Id = new EntityId(++_id), Name = "床", Transform = Transform.Identity };
        g.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "plane" });
        g.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Fixed = true });
        s.Entities.Add(g);
        s.Entities.Add(Ball(new Vec3d(0, 0.15, 0), Vec3d.Zero, r: 0.15, damping: 40, box: true));
        s.Entities.Add(Ball(new Vec3d(0.03, 0.47, 0), Vec3d.Zero, r: 0.15, damping: 40, box: true));
        using var h = new SimulationHost([new BodiesModule()]);
        h.Load(s);
        var soft = XpbdTests.Bodies(h).Soft;
        h.StepFrames(240);
        double v1s = soft.V.Average(v => v.Length);
        h.StepFrames(480);
        var lower = Center(soft, 0); var upper = Center(soft, 1);
        Assert.True(upper.Y > lower.Y + 0.29, $"上の箱が沈んだ ({lower.Y}, {upper.Y})");
        // 重なっている中央の範囲 (縁のふくらみを除く) で、上の箱の底と下の箱の天井の間のめり込み
        static bool Mid(Vec3d p) => Math.Abs(p.X) < 0.08 && Math.Abs(p.Z) < 0.08;
        double top = soft.X.Skip(soft.Bodies[0].NodeStart).Take(soft.Bodies[0].NodeCount).Where(Mid).Max(p => p.Y);
        double bottom = soft.X.Skip(soft.Bodies[1].NodeStart).Take(soft.Bodies[1].NodeCount).Where(Mid).Min(p => p.Y);
        Assert.True(bottom > top - 0.005, $"互いに 5 mm より深くめり込んだ ({top - bottom})");
        Assert.True(Math.Abs(upper.X - lower.X) < 0.05 && Math.Abs(upper.Z - lower.Z) < 0.05, "崩れた");
        // ずらして載せた上の箱は全体として揺りかごのように揺れる (変形でない動きなので、減衰は接触の摩擦だけでゆっくり)。揺れが減っていけばよい
        double v3s = soft.V.Average(v => v.Length);
        Assert.True(v3s < 0.05 && v3s < 0.6 * v1s, $"揺れが減らない ({v1s} → {v3s} m/s)");
    }
}
