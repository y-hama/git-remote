using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Fluid;
using Env3D.Simulation.Control;
using Xunit.Abstractions;

namespace Env3D.Validation.Tests.Fluid;

/// <summary>V09-2: ダム崩壊 (水の柱の崩れ)。</summary>
public sealed class DamBreakTests(ITestOutputHelper output)
{
    /// <summary>一辺 a の正方形の断面の水の柱 (奥行き w) を左の壁と両側の壁の間に置き、床 (平面) の上で崩す。</summary>
    internal static SceneDocument Column(double a, double d, double w)
    {
        var s = new SceneDocument();
        s.Settings.Gravity = new Vec3d(0, -9.81, 0);
        s.Settings.BaseDt = 1e-3;
        long id = 1;
        void Wall(Vec3d c, Vec3d half)
        {
            var e = new EntityDocument { Id = new EntityId(id++), Name = "壁", Transform = new Transform(c, Quatd.Identity, new Vec3d(1, 1, 1)) };
            e.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = half });
            e.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Fixed = true });
            s.Entities.Add(e);
        }
        var floor = new EntityDocument { Id = new EntityId(id++), Name = "床" };
        floor.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "plane" });
        s.Entities.Add(floor);
        // 壁は床より下まで伸ばす (床の高さで終わると、壁の下の面へ押し出された粒子が壁の下をくぐって漏れる)
        double t = 2 * d, len = 8 * a, hz = 0.5 * w, y0 = -2 * t, y1 = 1.5 * a, yc = 0.5 * (y0 + y1), hy = 0.5 * (y1 - y0);
        Wall(new Vec3d(-t, yc, 0), new Vec3d(t, hy, hz + 2 * t));                 // 左の壁
        Wall(new Vec3d(0.5 * len, yc, -hz - t), new Vec3d(0.5 * len, hy, t));     // 手前
        Wall(new Vec3d(0.5 * len, yc, hz + t), new Vec3d(0.5 * len, hy, t));      // 奥
        var water = new EntityDocument { Id = new EntityId(100), Name = "水", Transform = new Transform(new Vec3d(0.5 * a, 0.5 * a, 0), Quatd.Identity, new Vec3d(1, 1, 1)) };
        water.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(0.5 * a, 0.5 * a, hz) });
        water.SetComponent(FluidVolumeComponent.Name, new FluidVolumeComponent { Fluid = "water", Spacing = d, Display = "particles" });
        s.Entities.Add(water);
        return s;
    }

    /// <summary>
    /// V09-2: Martin &amp; Moyce (1952) の正方形の柱 (a = 2.25 インチ = 57 mm) と同じ大きさ。t* = t √(g/a) = 1〜2.5 の先端の平均の速さ v/√(g a) が、
    /// 実験の範囲 (Lobovsky ら 2014 の表 1: Martin &amp; Moyce 1.48 (57 mm)・1.69 (114 mm)、Dressler 1954 1.54〜1.74) に入り、
    /// 粘性のない浅水の解 (Ritter、2) より遅い。測定 1.666 (一辺 20 粒子)、1.672 (30)、1.648 (40)。奥行きを 6 粒子から 16 粒子にすると 1.647。
    /// 原論文の先端の位置の表は確かな写しが手に入らず、実験どうしの差 (板を抜く速さ・床の粗さ) が ±10% あるので、5% の一致ではなく範囲で判定する。
    /// </summary>
    [Fact]
    public void V09_2_DamBreak_FrontVelocity()
    {
        double a = 0.05715, d = a / 20, w = 6 * d, g = 9.81;
        using var h = new SimulationHost([new FluidModule()]);
        h.Load(Column(a, d, w));
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        var f = (FluidState)h.State!.Modules[FluidModule.ModuleIdValue];
        var sw = System.Diagnostics.Stopwatch.StartNew();
        var ts = new List<double>(); var zs = new List<double>();
        double tScale = Math.Sqrt(a / g);
        while (h.State!.Time < 2.5 * tScale)
        {
            h.StepFrames(1);
            Assert.NotEqual(SimStatus.Faulted, h.Status);
            // 先端: 跳ねた 1 粒子に左右されないよう、奥行きの 1 列分 (w/d 個) 目に先にある粒子の位置
            int nz = (int)Math.Round(w / d);
            double front = f.Solver!.X.Where(p => p.Y < 0.5 * a).Select(p => p.X).OrderByDescending(x => x).ElementAt(nz - 1) + 0.5 * d;
            ts.Add(h.State.Time / tScale); zs.Add(front / a);
        }
        for (int k = 0; k < ts.Count; k += Math.Max(1, ts.Count / 15)) output.WriteLine($"t* {ts[k]:F3} (T = {ts[k] * Math.Sqrt(2):F3})  Z {zs[k]:F3}");
        // t* = 1〜2.5 の平均の先端の速さ (最小二乗の傾き)
        var idx = Enumerable.Range(0, ts.Count).Where(k => ts[k] >= 1).ToArray();
        double mt = idx.Average(k => ts[k]), mz = idx.Average(k => zs[k]);
        double slope = idx.Sum(k => (ts[k] - mt) * (zs[k] - mz)) / idx.Sum(k => (ts[k] - mt) * (ts[k] - mt));
        output.WriteLine($"v/√(gH) = {slope:F3}  ({f.Solver!.Count} 粒子、{sw.Elapsed.TotalSeconds:F0} s)");
        Assert.True(slope >= 1.48 && slope <= 1.74, $"先端の速さ {slope:F3} √(g a) (実験 1.48〜1.74)");
        for (int k = 1; k < zs.Count; k++) Assert.True(zs[k] >= zs[k - 1] - 0.05, $"先端が戻った t* {ts[k]:F3}");
        Assert.All(f.Solver.X, p => Assert.True(p.X > -1e-9 && p.Y > -1e-9 && Math.Abs(p.Z) < 0.5 * w + 1e-9, $"壁から漏れた {p}"));
    }
}
