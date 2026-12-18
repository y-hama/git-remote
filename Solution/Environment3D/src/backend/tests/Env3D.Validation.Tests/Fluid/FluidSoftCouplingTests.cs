using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Physics.Fluid;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;
using Xunit.Abstractions;

namespace Env3D.Validation.Tests.Fluid;

/// <summary>S09-T10: 液体と変形体の連成 (四面体の重心座標で動く境界粒子、頂点ごとの力積と熱の受け渡し)。</summary>
public sealed class FluidSoftCouplingTests(ITestOutputHelper output)
{
    private static void MakeSoft(EntityDocument e, double damping = 0, int resolution = 4)
    {
        var body = new BodyComponent { Kind = "deformable", Resolution = resolution, Damping = damping, Velocity = e.GetComponent<BodyComponent>(BodyComponent.Name)?.Velocity ?? Vec3d.Zero };
        e.SetComponent(BodyComponent.Name, body);
    }

    private static (Vec3d X, Vec3d P, double M) SoftCenter(BodiesState b)
    {
        var s = b.Soft; double m = 0; Vec3d x = Vec3d.Zero, p = Vec3d.Zero;
        for (int i = 0; i < s.NodeCount; i++)
        {
            double mi = 1 / s.InvMass[i];
            m += mi; x += mi * s.X[i]; p += mi * s.V[i];
        }
        return (x / m, p, m);
    }

    /// <summary>
    /// 変形体の箱 (密度 500、E = 1 MPa) が水に浮き、アルキメデスの深さ (高さの半分) で釣り合う (V09-5 の変形体版)。
    /// この硬さでは変形の振動が刻みで解けないので剛体の動きだけをやり取りする (液体の圧力のひずみ p/E ~ 4e-4 は無視できる)。
    /// </summary>
    [Fact]
    public void SoftFloatingBox_SitsAtArchimedesDepth()
    {
        double a = 0.1, depth = 0.1, hb = 0.04, rhoBox = 500, d = 0.01;
        var scene = FluidCouplingTests.Tank(a, depth, hb, rhoBox, d);
        var box = scene.Entities.Single(e => e.Id == new EntityId(100));
        MakeSoft(box, damping: 5);
        using var h = new SimulationHost([new BodiesModule(), new FluidModule()]);
        var mon = new InvariantMonitor(h, new DiagnosticsHub());
        h.Load(scene);
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        var f = (FluidState)h.State!.Modules[FluidModule.ModuleIdValue];
        var b = (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue];
        Assert.Equal(1, f.CoupledBodies);
        Assert.Single(b.Soft.Bodies);
        double draftExact = 2 * hb * rhoBox / 1000;
        var sw = System.Diagnostics.Stopwatch.StartNew();
        double sum = 0, sumS = 0; int cnt = 0, nAvg = 0;
        while (h.State!.Time < 3.0)
        {
            h.StepFrames(10);
            Assert.NotEqual(SimStatus.Faulted, h.Status);
            var c = SoftCenter(b);
            if (cnt % 10 == 0) { mon.Check(h); output.WriteLine($"t={h.State.Time:F3} y={c.X.Y:F5} v={c.P.Y / c.M:F4} energy {mon.Tracks.Single(t => t.Invariant.Key == "system.energyBalance").LastError:E2}"); }
            if (h.State.Time > 2) { sum += c.X.Y; sumS += FluidCouplingTests.Surface(f.Solver!.X, d, hb + 2 * d); nAvg++; }
            cnt++;
        }
        double y = sum / nAvg, sf = sumS / nAvg;
        double draft = sf - (y - hb);
        output.WriteLine($"mean y {y:F5}, surface {sf:F5}, draft {draft:F5} exact {draftExact:F5}; {sw.Elapsed.TotalSeconds:F1} s, steps {h.State.Step}");
        Assert.True(Math.Abs(draft / draftExact - 1) < 0.02, $"沈む深さ {draft:F5} m (アルキメデス {draftExact:F5} m)");
        mon.Check(h);
        var sys = mon.Tracks.Single(t => t.Invariant.Key == "system.energyBalance");
        Assert.True(sys.Applicable);
        output.WriteLine($"energy balance max {sys.MaxError:E2}");
        Assert.True(sys.MaxError < 1e-2, $"エネルギーの収支 {sys.MaxError:E2}");
    }

    /// <summary>無重力で水の球に変形体の箱をぶつける (外力なし)。</summary>
    private static SceneDocument SoftIntoDrop(double dt, double e = 1e5)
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
        box.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Density = 500, YoungModulus = e, PoissonRatio = 0.3 });
        box.SetComponent(BodyComponent.Name, new BodyComponent { Kind = "deformable", Resolution = 4, Velocity = new Vec3d(1, 0, 0) });
        s.Entities.Add(box);
        return s;
    }

    /// <summary>
    /// 外力のない衝突 (柔らかい箱 E = 0.1 MPa: 2 次の変形もやり取りする) で、水と変形体の運動量・角運動量の和が保たれる
    /// (未着の力積を含めて丸めの誤差だけ)。全体のエネルギーの収支の誤差 (約 11%) は受け渡し型の遅れによる付加質量の誤差で、
    /// 刻みを小さくしても減らない (液体より軽い物体の変形の動きを、遅れた力で駆動するため。剛体の箱は 5%)。
    /// </summary>
    [Fact]
    public void SoftIntoDrop_ConservesMomentumAndAngularMomentum() => SoftDrop(5e-4);

    private void SoftDrop(double dt)
    {
        using var h = new SimulationHost([new BodiesModule(), new FluidModule()]);
        var mon = new InvariantMonitor(h, new DiagnosticsHub());
        h.Load(SoftIntoDrop(dt));
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        var f = (FluidState)h.State!.Modules[FluidModule.ModuleIdValue];
        var b = (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue];
        var sol = f.Solver!;
        var id = new EntityId(2);
        (Vec3d P, Vec3d L) Totals()
        {
            Vec3d p = Vec3d.Zero, l = Vec3d.Zero;
            for (int i = 0; i < sol.Count; i++) { p += sol.Mass * sol.V[i]; l += Vec3d.Cross(sol.X[i], sol.Mass * sol.V[i]); }
            var s = b.Soft;
            var pend = h.Accumulated.CurrentNodes(id);
            for (int i = 0; i < s.NodeCount; i++)
            {
                var pi = s.V[i] / s.InvMass[i];
                if (pend is not null) pi += new Vec3d(pend[4 * i], pend[4 * i + 1], pend[4 * i + 2]);   // 次のステップで頂点に渡る力積
                p += pi; l += Vec3d.Cross(s.X[i], pi);
            }
            return (p, l);
        }
        var (p0, l0) = Totals();
        double v0 = SoftCenter(b).P.X / SoftCenter(b).M;
        h.StepFrames((int)Math.Round(0.1 / dt));
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        mon.Check(h);
        var (p1, l1) = Totals();
        var c = SoftCenter(b);
        double dp = (p1 - p0).Length / p0.Length;
        // 角運動量は原点の周り。基準は箱の運動量 × 大きさ
        double dl = (l1 - l0).Length / (p0.Length * 0.1);
        var sys = mon.Tracks.Single(t => t.Invariant.Key == "system.energyBalance");
        output.WriteLine($"dt={dt}: box v {v0:F3} → {c.P.X / c.M:F3}; momentum {dp:E2}, angular {dl:E2}, energy {sys.LastError:E2} (max {sys.MaxError:E2}), deformation modes {!b.SoftModesOf(b.Soft.Bodies[0], dt).Rigid}");
        Assert.False(b.SoftModesOf(b.Soft.Bodies[0], dt).Rigid);
        Assert.True(c.P.X / c.M < 0.6, "箱が水に止められていない");
        Assert.True(dp < 1e-4, $"運動量 {dp:E2}");
        Assert.True(dl < 1e-3, $"角運動量 {dl:E2}");
        Assert.True(sys.Applicable);
        Assert.True(sys.LastError < 0.15, $"エネルギー {sys.LastError:E2}");
    }

    /// <summary>
    /// 熱い変形体を冷たい水に沈める: 水の熱エネルギー + 物体の熱エネルギー + 未着の熱 が保たれ (頂点へ配る重みの和が 1)、物体は冷え、水は温まる。
    /// </summary>
    [Fact]
    public void HotSoftBody_ExchangesHeatConservatively()
    {
        var s = new SceneDocument();
        s.Settings.Gravity = Vec3d.Zero;
        s.Settings.BaseDt = 2e-3;
        var water = new EntityDocument { Id = new EntityId(1), Name = "水" };
        water.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 0.08 });
        water.SetComponent(FluidVolumeComponent.Name, new FluidVolumeComponent { Spacing = 0.01, Temperature = 280 });
        s.Entities.Add(water);
        // 水の球の中に重ねて置く (重なった水の粒子は境界の圧力で押し出される)。動かないように静かに
        var box = new EntityDocument { Id = new EntityId(2), Name = "熱い箱" };
        box.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.1, 0.02, 0.02) });
        box.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Density = 1000, YoungModulus = 1e6, PoissonRatio = 0.3, InitialTemperature = 360, SpecificHeat = 1000, ThermalConductivity = 50 });
        box.SetComponent(BodyComponent.Name, new BodyComponent { Kind = "deformable", Resolution = 10, Damping = 20 });
        s.Entities.Add(box);
        using var h = new SimulationHost([new BodiesModule(), new FluidModule()]);
        var mon = new InvariantMonitor(h, new DiagnosticsHub());
        h.Load(s);
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        var f = (FluidState)h.State!.Modules[FluidModule.ModuleIdValue];
        var b = (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue];
        double Pending() { var a = h.Accumulated.CurrentNodes(new EntityId(2)); double q = 0; if (a is not null) for (int i = 3; i < a.Length; i += 4) q += a[i]; return q; }
        double Total() => f.ThermalEnergy() + b.Thermal.Energy() + b.Thermal.HeatOut + Pending();   // HeatOut: 物体から環境へ放射で出た熱
        double e0 = Total(), w0 = f.ThermalEnergy(), bt0 = b.Thermal.NodeT.Average();
        h.StepFrames(100);
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        mon.Check(h);
        double e1 = Total(), moved = f.ThermalEnergy() - w0;
        output.WriteLine($"water +{moved:E3} J, body T {bt0:F2} → {b.Thermal.NodeT.Average():F2}, total drift {(e1 - e0) / moved:E2} (of moved), fluid out {f.HeatOut:E2}");
        Assert.True(moved > 0, "水が温まっていない");
        Assert.True(b.Thermal.HeatIn < 0 && Math.Abs(b.Thermal.HeatIn - f.HeatSent + Pending()) < 1e-9 * moved, "物体が液体に渡した熱と液体が受け取った熱が合わない");
        Assert.True(Math.Abs(e1 - e0) < 1e-6 * moved, $"熱の和のずれ {e1 - e0:E3} J");
        Assert.Equal(0, f.HeatOut);
        foreach (var key in new[] { "fluid.heatBalance", "stat.energyBalance" })
            if (mon.Tracks.SingleOrDefault(t => t.Invariant.Key == key) is { Applicable: true } tr) output.WriteLine($"{key} {tr.MaxError:E2}");
    }

    [Fact]
    public void SoftCoupledSnapshot_RestoresAndContinuesIdentically()
    {
        using var a = new SimulationHost([new BodiesModule(), new FluidModule()]);
        a.Load(SoftIntoDrop(5e-4));
        a.StepFrames(90);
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
        Assert.Equal(ba.Soft.X, bb.Soft.X);
        Assert.Equal(fa.CouplingWork, fb.CouplingWork);
    }
}
