using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Physics.Fluid;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;
using Env3D.Simulation.Modules;
using Xunit.Abstractions;

namespace Env3D.Validation.Tests.Fluid;

/// <summary>S09-T03: 液体と剛体の連成 (動く境界粒子、力とトルクの受け渡し)。</summary>
public sealed class FluidCouplingTests(ITestOutputHelper output)
{
    /// <summary>
    /// 床と 4 枚の固定の壁で囲んだ水槽 (内のり 2a × 2a) に深さ depth の水、その上に密度 rhoBox の立方体 (半辺 hb) を水面すれすれから落とす。
    /// </summary>
    internal static SceneDocument Tank(double a, double depth, double hb, double rhoBox, double d, double gap = 0.005)
    {
        var s = new SceneDocument();
        s.Settings.Gravity = new Vec3d(0, -9.81, 0);
        s.Settings.BaseDt = 2e-3;
        long id = 1;
        var floor = new EntityDocument { Id = new EntityId(id++), Name = "床" };
        floor.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "plane" });
        s.Entities.Add(floor);
        double t = 0.02, hy = 0.5 * depth + 2 * hb;   // 壁の半分の厚さ・高さ
        foreach (var (c, half) in new[]
        {
            (new Vec3d(a + t, hy, 0), new Vec3d(t, hy, a + 2 * t)), (new Vec3d(-a - t, hy, 0), new Vec3d(t, hy, a + 2 * t)),
            (new Vec3d(0, hy, a + t), new Vec3d(a, hy, t)), (new Vec3d(0, hy, -a - t), new Vec3d(a, hy, t)),
        })
        {
            var w = new EntityDocument { Id = new EntityId(id++), Name = "壁", Transform = new Transform(c, Quatd.Identity, new Vec3d(1, 1, 1)) };
            w.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = half });
            w.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Fixed = true });
            s.Entities.Add(w);
        }
        var water = new EntityDocument { Id = new EntityId(id++), Name = "水", Transform = new Transform(new Vec3d(0, 0.5 * depth, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        water.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(a, 0.5 * depth, a) });
        water.SetComponent(FluidVolumeComponent.Name, new FluidVolumeComponent { Spacing = d });
        s.Entities.Add(water);
        var box = new EntityDocument { Id = new EntityId(100), Name = "浮き", Transform = new Transform(new Vec3d(0, depth + hb + gap, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        box.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(hb, hb, hb) });
        box.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Density = rhoBox, Restitution = 0 });
        box.SetComponent(BodyComponent.Name, new BodyComponent());
        s.Entities.Add(box);
        return s;
    }

    [Fact]
    public void V09_5_FloatingBox_SitsAtArchimedesDepth()
    {
        double a = 0.1, depth = 0.1, hb = 0.04, rhoBox = 500, d = 0.01;
        using var h = new SimulationHost([new BodiesModule(), new FluidModule()]);
        var mon = new InvariantMonitor(h, new DiagnosticsHub());
        h.Load(Tank(a, depth, hb, rhoBox, d));
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        var f = (FluidState)h.State!.Modules[FluidModule.ModuleIdValue];
        var b = (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue];
        Assert.Equal(1, f.CoupledBodies);
        int i = Array.IndexOf(b.Ids, new EntityId(100));
        double draftExact = 2 * hb * rhoBox / 1000;
        // 水面の高さは水の体積と沈んだ部分の体積から: (N d³ + (2hb)² draft) / (2a)²
        // 体積から見積もった水面 (参考): (N d³ + (2hb)² draft) / (2a)²。判定は箱から離れたところで測った水面を基準にする
        double surface = (f.Solver!.Count * d * d * d + 4 * hb * hb * draftExact) / (4 * a * a);
        var sw = System.Diagnostics.Stopwatch.StartNew();
        double sum = 0, sumS = 0; int cnt = 0, nAvg = 0;
        while (h.State!.Time < 3.0)
        {
            h.StepFrames(10);
            Assert.NotEqual(SimStatus.Faulted, h.Status);
            if (cnt % 10 == 0) { mon.Check(h); output.WriteLine($"t={h.State.Time:F3} y={b.Position[i].Y:F5} v={b.Velocity[i].Y:F4} energy {mon.Tracks.Single(t => t.Invariant.Key == "system.energyBalance").LastError:E2}"); }
            if (h.State.Time > 2) { sum += b.Position[i].Y; sumS += Surface(f.Solver!.X, d, hb + 2 * d); }
            cnt++;
            if (h.State.Time > 2) nAvg++;
        }
        double y = sum / nAvg, sf = sumS / nAvg;   // 2 s 以降の平均 (揺れが残るので)
        double draft = sf - (y - hb);
        output.WriteLine($"mean y {y:F5}, surface {sf:F5} (from volume {surface:F5}), draft {draft:F5} exact {draftExact:F5}");
        Assert.True(Math.Abs(draft / draftExact - 1) < 0.02, $"沈む深さ {draft:F5} m (アルキメデス {draftExact:F5} m)");
        mon.Check(h);
        var sys = mon.Tracks.Single(t => t.Invariant.Key == "system.energyBalance");
        Assert.True(sys.Applicable);
        output.WriteLine($"energy balance max {sys.MaxError:E2}");
        output.WriteLine($"{sw.Elapsed.TotalSeconds:F1} s, steps {h.State.Step}");
    }

    /// <summary>無重力で水の球に箱をぶつける (外力なし: 水と箱の運動量の和とエネルギーの和が保たれる)。</summary>
    private static SceneDocument BoxIntoDrop(double dt)
    {
        var s = new SceneDocument();
        s.Settings.Gravity = Vec3d.Zero;
        s.Settings.BaseDt = dt;
        var water = new EntityDocument { Id = new EntityId(1), Name = "水", Transform = new Transform(Vec3d.Zero, Quatd.Identity, new Vec3d(1, 1, 1)) };
        water.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 0.06 });
        water.SetComponent(FluidVolumeComponent.Name, new FluidVolumeComponent { Spacing = 0.01 });
        s.Entities.Add(water);
        var box = new EntityDocument { Id = new EntityId(2), Name = "箱", Transform = new Transform(new Vec3d(-0.1, 0.01, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        box.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.02, 0.02, 0.02) });
        box.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Density = 500 });
        box.SetComponent(BodyComponent.Name, new BodyComponent { Velocity = new Vec3d(1, 0, 0) });
        s.Entities.Add(box);
        return s;
    }

    private (double Momentum, double Energy) Drop(double dt)
    {
        using var h = new SimulationHost([new BodiesModule(), new FluidModule()]);
        var mon = new InvariantMonitor(h, new DiagnosticsHub());
        h.Load(BoxIntoDrop(dt));
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        var f = (FluidState)h.State!.Modules[FluidModule.ModuleIdValue];
        var b = (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue];
        var sol = f.Solver!;
        Vec3d P() => sol.Mass * sol.V.Aggregate(Vec3d.Zero, (a, v) => a + v) + b.Mass[0] * b.Velocity[0]
            + h.Accumulated.CurrentImpulse(new EntityId(2)).J;   // 次のステップで箱に渡る力積 (1 ステップ遅れ)
        var p0 = P();
        h.StepFrames((int)Math.Round(0.1 / dt));
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        mon.Check(h);
        var sys = mon.Tracks.Single(t => t.Invariant.Key == "system.energyBalance");
        Assert.True(sys.Applicable);
        Assert.True(b.Velocity[0].X < 0.6, "箱が水に止められていない");
        double dp = (P() - p0).Length / p0.Length;
        output.WriteLine($"dt={dt}: box v={b.Velocity[0]} momentum {dp:E2} energy {sys.LastError:E2}, fluid dissipated {f.Dissipated / (0.5 * b.Mass[0]):F3}");
        return (dp, sys.LastError);
    }

    /// <summary>
    /// 外力のない衝突では、水と箱の運動量の和が保たれる (境界の力積と押し出しの反作用を箱に渡すので、丸めの誤差だけ)。
    /// エネルギーの収支の誤差は 1 ステップ遅れの受け渡しによるもので、刻みを半分にすると小さくなる。
    /// </summary>
    [Fact]
    public void BoxIntoDrop_ConservesMomentum_EnergyErrorShrinksWithDt()
    {
        var a = Drop(5e-4);
        var b = Drop(2.5e-4);
        Assert.True(a.Momentum < 1e-4 && b.Momentum < 1e-4, $"{a} {b}");
        Assert.True(a.Energy < 0.08 && b.Energy < 0.8 * a.Energy, $"{a} {b}");
    }

    [Fact]
    public void CoupledSnapshot_RestoresAndContinuesIdentically()
    {
        using var a = new SimulationHost([new BodiesModule(), new FluidModule()]);
        a.Load(BoxIntoDrop(5e-4));
        a.StepFrames(90);   // 衝突の途中
        using var ms = new MemoryStream();
        Env3D.Simulation.Persistence.Snapshot.Save(a, ms);
        a.StepFrames(20);
        using var b = new SimulationHost([new BodiesModule(), new FluidModule()]);
        ms.Position = 0;
        Env3D.Simulation.Persistence.Snapshot.Load(b, ms);
        b.StepFrames(20);
        var fa = (FluidState)a.State!.Modules[FluidModule.ModuleIdValue];
        var fb = (FluidState)b.State!.Modules[FluidModule.ModuleIdValue];
        var ba = (BodiesState)a.State!.Modules[BodiesModule.ModuleIdValue];
        var bb = (BodiesState)b.State!.Modules[BodiesModule.ModuleIdValue];
        Assert.Equal(fa.Solver!.X, fb.Solver!.X);
        Assert.Equal(ba.Position[0], bb.Position[0]);
        Assert.Equal(ba.AngularVelocity[0], bb.AngularVelocity[0]);
        Assert.Equal(fa.CouplingWork, fb.CouplingWork);
    }

    /// <summary>浮きから離れたところの水面の高さ (柱ごとの一番上の粒子の中心 + d/2 の平均)。</summary>
    internal static double Surface(Vec3d[] x, double d, double exclude)
    {
        var top = new Dictionary<(long, long), double>();
        foreach (var p in x)
        {
            if (Math.Abs(p.X) < exclude && Math.Abs(p.Z) < exclude) continue;
            var k = ((long)Math.Floor(p.X / d), (long)Math.Floor(p.Z / d));
            top[k] = top.TryGetValue(k, out var v) ? Math.Max(v, p.Y) : p.Y;
        }
        return top.Values.Average() + 0.5 * d;
    }
}
