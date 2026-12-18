using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Physics.Fluid;
using Env3D.Physics.Fluid.Sph;
using Env3D.Simulation.Control;
using Xunit.Abstractions;

namespace Env3D.Validation.Tests.Fluid;

/// <summary>S09-T07: 降着円盤 (中心天体の重力、ケプラー回転、α 粘性、吸い込み)。</summary>
public sealed class AccretionDiskTests(ITestOutputHelper output)
{
    /// <summary>
    /// 物理的な粘性 (Monaghan 2005 の形、ξ = 10) の係数の確かめ: 周期の箱のずれの波 v_x = A sin(k y) が exp(−ν k² t) で減衰する。
    /// 音速は流れの 10 倍 (音速が大きいと、ずれた格子に圧力が戻す力が出て減衰が止まる。SPH の格子の弾性)。
    /// </summary>
    [Fact]
    public void ShearViscosity_DecaysAtNuK2()
    {
        double d = 0.05, nu = 0.01, amp = 0.01;
        int nx = 20, ny = 20, nz = 10;
        var x = new List<Vec3d>();
        for (int k = 0; k < nz; k++) for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++) x.Add(new Vec3d((i + 0.5) * d, (j + 0.5) * d, (k + 0.5) * d));
        int n = x.Count;
        var box = new PeriodicBox(Vec3d.Zero, new Vec3d(nx * d, ny * d, nz * d), true, true, true);
        double rho = 1, cs = 0.1, gamma = 1.4, p = rho * cs * cs / gamma;
        var s = CompressibleSphSolver.Create([.. x], Enumerable.Repeat(rho * d * d * d, n).ToArray(), Enumerable.Repeat(p / ((gamma - 1) * rho), n).ToArray(), gamma, Vec3d.Zero,
            periodic: box, initialH: 3.2 * d);
        s.ViscosityAlpha = 0; s.ViscosityBeta = 0; s.ConductivityAlpha = 0;
        s.Nu = Enumerable.Repeat(nu, n).ToArray();
        double kw = 2 * Math.PI / (ny * d);
        for (int i = 0; i < n; i++) s.V[i] = new Vec3d(amp * Math.Sin(kw * s.X[i].Y), 0, 0);
        double Amp()
        {
            double a = 0, b = 0;
            for (int i = 0; i < n; i++) { double sn = Math.Sin(kw * s.X[i].Y); a += s.V[i].X * sn; b += sn * sn; }
            return a / b;
        }
        double a0 = Amp(), tEnd = 1.0 / (nu * kw * kw);   // e 分の 1 まで
        while (s.Time < tEnd) s.Step(Math.Min(s.MaxStableDt(), tEnd - s.Time));
        double rate = -Math.Log(Amp() / a0) / s.Time, exact = nu * kw * kw;
        output.WriteLine($"減衰率 {rate:F5} (解析 {exact:F5})、誤差 {rate / exact - 1:P2}");
        Assert.True(Math.Abs(rate / exact - 1) < 0.03, $"{rate} {exact}");
    }

    /// <summary>G = 1、質量 1 の中心天体 (固定の球)、半径 r_in の吸い込み、半径 1 の円柱の気体 (音速 cs) をケプラー回転で置く。</summary>
    internal static SceneDocument Disk(double d, double alpha, double cs = 0.05, double rIn = 0.3, int layers = 3)
    {
        var s = new SceneDocument();
        s.Settings.Gravity = Vec3d.Zero;
        s.Settings.MutualGravity = true;
        s.Settings.GravitationalConstant = 1;
        s.Settings.BaseDt = 0.05;
        var star = new EntityDocument { Id = new EntityId(1), Name = "中心天体" };
        star.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 0.1 });
        star.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Fixed = true, Density = 1 / (4.0 / 3 * Math.PI * 1e-3) });
        s.Entities.Add(star);
        var sink = new EntityDocument { Id = new EntityId(2), Name = "内縁" };
        sink.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = rIn });
        sink.SetComponent(FluidSinkComponent.Name, new FluidSinkComponent());
        s.Entities.Add(sink);
        var disk = new EntityDocument { Id = new EntityId(3), Name = "円盤" };
        disk.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "cylinder", Radius = 1, HalfHeight = 0.5 * layers * d });
        disk.SetComponent(FluidVolumeComponent.Name, new FluidVolumeComponent
        { Fluid = "gas", Spacing = d, Density = 1, Pressure = cs * cs / 1.4, Gamma = 1.4, Orbit = "kepler", Alpha = alpha, Display = "particles" });
        s.Entities.Add(disk);
        return s;
    }

    private static (double Mass, Vec3d L) Totals(FluidState f)
    {
        var g = f.Gas!;
        double m = f.AccretedMass; var l = f.AccretedAngularMomentum;
        for (int i = 0; i < g.Count; i++) { m += g.M[i]; l += g.M[i] * Vec3d.Cross(g.X[i], g.V[i]); }
        return (m, l);
    }

    /// <summary>V09-7: 粘性 0 の円盤の回転の速さが √(GM/r) と 1% で一致。質量 (+ 吸い込んだ分) と角運動量が保たれる。</summary>
    [Fact]
    public void V09_7_KeplerRotation()
    {
        using var h = new SimulationHost([new FluidModule()]);
        h.Load(Disk(0.03, 0, cs: 0.02, layers: 2));   // 冷たく薄い円盤 (圧力の支えは (c_s / v_K)² の程度。厚いと面へ縮むときの加熱で音速が上がる)
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        var f = (FluidState)h.State!.Modules[FluidModule.ModuleIdValue];
        var (m0, l0) = Totals(f);
        output.WriteLine($"{f.Gas!.Count} 粒子 (吸い込み {f.AccretedMass / m0:P1})");
        var sw = System.Diagnostics.Stopwatch.StartNew();
        while (h.State!.Time < 3.0) { h.StepFrames(20); Assert.NotEqual(SimStatus.Faulted, h.Status); }
        var g = f.Gas!;
        double sum = 0, sumZ = 0, sumVr = 0; int n = 0;
        for (int i = 0; i < g.Count; i++)
        {
            var p = g.X[i];
            double R = Math.Sqrt(p.X * p.X + p.Z * p.Z);
            if (R < 0.45 || R > 0.8 || Math.Abs(p.Y) > 0.03) continue;
            var ephi = Vec3d.Cross(new Vec3d(0, 1, 0), new Vec3d(p.X, 0, p.Z) / R);
            sum += Vec3d.Dot(g.V[i], ephi) / Math.Sqrt(R * R / Math.Pow(p.LengthSquared, 1.5)); n++;   // その位置の円軌道の速さ √(G M R² / r³)
            sumZ += g.SoundSpeed[i] * Math.Sqrt(R); sumVr += Vec3d.Dot(g.V[i], new Vec3d(p.X, 0, p.Z) / R) / Math.Sqrt(1 / R);
        }
        double ratio = sum / n;
        var (m1, l1) = Totals(f);
        output.WriteLine($"t={h.State.Time:F2}, {h.State.Step} ステップ, {sw.Elapsed.TotalSeconds:F0} s: v_φ/v_K = {ratio:F5} ({n} 粒子)、質量 {(m1 - m0) / m0:E1}、角運動量 {(l1 - l0).Length / l0.Length:E2}、吸い込み {f.AccretedMass / m0:P1}, c_s/v_K {sumZ / n:F4}, v_R/v_K {sumVr / n:F4}");
        Assert.True(Math.Abs(ratio - 1) < 0.01, $"{ratio}");
        Assert.True(Math.Abs(m1 - m0) < 1e-12 * m0);
        Assert.True((l1 - l0).Length < 1e-3 * l0.Length, $"{(l1 - l0).Length / l0.Length}");
    }

    /// <summary>α 粘性で角運動量が外へ運ばれ、質量が内側へ流れる (中心へ吸い込まれる質量が α = 0 より多い)。角運動量は保たれる。</summary>
    [Fact]
    public void AlphaViscosity_DrivesMassInward()
    {
        double Run(double alpha)
        {
            using var h = new SimulationHost([new FluidModule()]);
            h.Load(Disk(0.04, alpha, cs: 0.1));
            var f = (FluidState)h.State!.Modules[FluidModule.ModuleIdValue];
            var (m0, l0) = Totals(f);
            double acc0 = f.AccretedMass;
            while (h.State!.Time < 1.5) { h.StepFrames(20); Assert.NotEqual(SimStatus.Faulted, h.Status); }
            var (m1, l1) = Totals(f);
            double inflow = (f.AccretedMass - acc0) / m0;
            output.WriteLine($"α={alpha}: 吸い込み {inflow:P2}、角運動量 {(l1 - l0).Length / l0.Length:E2}、{h.State.Step} ステップ");
            Assert.True((l1 - l0).Length < 1e-3 * l0.Length);
            return inflow;
        }
        double a0 = Run(0), a1 = Run(0.3);
        Assert.True(a1 > a0 + 0.005, $"{a0} {a1}");
    }

    /// <summary>吸い込みで粒子が減った後のスナップショットから、続きがビット一致する。</summary>
    [Fact]
    public void DiskSnapshot_AfterAccretion_ContinuesIdentically()
    {
        using var a = new SimulationHost([new FluidModule()]);
        a.Load(Disk(0.05, 0.1, cs: 0.1));
        a.StepFrames(40);
        var fa = (FluidState)a.State!.Modules[FluidModule.ModuleIdValue];
        int n0 = fa.Gas!.Count;
        using var ms = new MemoryStream();
        Env3D.Simulation.Persistence.Snapshot.Save(a, ms);
        a.StepFrames(20);
        using var b = new SimulationHost([new FluidModule()]);
        ms.Position = 0;
        Env3D.Simulation.Persistence.Snapshot.Load(b, ms);
        b.StepFrames(20);
        var fb = (FluidState)b.State!.Modules[FluidModule.ModuleIdValue];
        Assert.True(fa.Gas!.Count < n0 || fa.AccretedMass > 0);
        Assert.Equal(fa.Gas!.Count, fb.Gas!.Count);
        Assert.Equal(fa.Gas.X, fb.Gas!.X);
        Assert.Equal(fa.AccretedMass, fb.AccretedMass);
        Assert.Equal(fa.GasVolumes, fb.GasVolumes);
    }

    /// <summary>中心天体が剛体 (物体モジュール) なら、気体の重力の反作用を受けて動き、気体 + 天体 + 吸い込んだ分の運動量が保たれる。</summary>
    [Fact]
    public void MovingStar_ConservesMomentumWithGas()
    {
        var s = Disk(0.05, 0, cs: 0.1);
        var star = s.Entities.Single(e => e.Id == new EntityId(1));
        star.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent { Density = 1 / (4.0 / 3 * Math.PI * 1e-3) });
        star.SetComponent(BodyComponent.Name, new BodyComponent());
        // 円盤を中心からずらして、天体に正味の力が働くように
        var disk = s.Entities.Single(e => e.Id == new EntityId(3));
        disk.Transform = new Transform(new Vec3d(0.1, 0, 0), Quatd.Identity, new Vec3d(1, 1, 1));
        using var h = new SimulationHost([new BodiesModule(), new FluidModule()]);
        h.Load(s);
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        var f = (FluidState)h.State!.Modules[FluidModule.ModuleIdValue];
        var b = (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue];
        Vec3d P() => f.Gas!.Momentum() + f.AccretedMomentum + b.Mass[0] * b.Velocity[0] + h.Accumulated.CurrentImpulse(new EntityId(1)).J;
        var p0 = P();
        double scale = 0;
        for (int i = 0; i < f.Gas!.Count; i++) scale += f.Gas.M[i] * f.Gas.V[i].Length;
        h.StepFrames(40);
        var p1 = P();
        output.WriteLine($"天体の速度 {b.Velocity[0]}, 運動量の変化 {(p1 - p0).Length / scale:E2} (気体の運動量の大きさに対して)");
        Assert.True(b.Velocity[0].Length > 0, "天体が動いていない");
        Assert.True((p1 - p0).Length < 1e-10 * scale, $"{(p1 - p0).Length / scale}");
    }
}
