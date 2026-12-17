using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Physics.Electromagnetism;
using Env3D.Physics.Electromagnetism.Particles;
using Env3D.Physics.Statistical;
using Env3D.Simulation.Control;
using Env3D.Simulation.Grids;

namespace Env3D.Validation.Tests.Statistical;

/// <summary>熱浴と容器 (設計 08 §3、S08-T02)。気体はアルゴン (電荷 0 の粒子群)。</summary>
public sealed class HeatBathTests
{
    private const double KB = 1.380649e-23, M = 6.6335209e-26;

    private static SceneDocument Scene(double dt)
    {
        var s = new SceneDocument();
        s.Settings.Gravity = Vec3d.Zero;
        s.Settings.BaseDt = dt;
        return s;
    }

    private static EntityDocument Gas(int n, double t, double size, int seed = 1)
    {
        var e = new EntityDocument { Id = new EntityId(1), Name = "気体" };
        e.SetComponent(ParticleSetComponent.Name, new ParticleSetComponent
        {
            Species = "custom", Mass = M, ChargeNumber = 0, Count = n, Distribution = "box", Scale = size, Velocities = "thermal", Temperature = t, Seed = seed, Interacting = false,
        });
        return e;
    }

    private static EntityDocument Bath(double t, double friction)
    {
        var e = new EntityDocument { Id = new EntityId(2), Name = "熱浴" };
        e.SetComponent(HeatBathComponent.Name, new HeatBathComponent { Temperature = t, Friction = friction });
        return e;
    }

    private static EntityDocument Box(double half, string walls, double t = 300)
    {
        var e = new EntityDocument { Id = new EntityId(3), Name = "容器" };
        e.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(half, half, half) });
        e.SetComponent(ContainerComponent.Name, new ContainerComponent { Walls = walls, WallTemperature = t });
        return e;
    }

    private static SimulationHost Run(SceneDocument s)
    {
        var h = new SimulationHost([new ElectromagnetismModule(), new StatisticalModule()]);
        h.Load(s);
        Assert.NotEqual(SimStatus.Faulted, h.Status);
        return h;
    }

    private static EmState Em(SimulationHost h) => (EmState)h.State!.Modules[ElectromagnetismModule.ModuleIdValue];
    private static ThermalState Th(SimulationHost h) => (ThermalState)h.State!.Modules[StatisticalModule.ModuleIdValue];

    private static double MeanKinetic(EmState e) => e.Sets.U.Average(u => 0.5 * M * u.LengthSquared);

    /// <summary>
    /// V08-1・V08-2: 10 万個を 100 K から 300 K の熱浴に入れる。摩擦の時間 1/γ の 10 倍で落ち着いた後、
    /// 1/γ おきの 20 回の平均の運動エネルギーが (3/2) kT (0.5%)、速さの分布がマクスウェル・ボルツマン分布 (カイ二乗、有意水準 1%)。
    /// 自由な粒子では熱浴の更新 (オルンシュタイン・ウーレンベック過程の厳密な解) に刻みの誤差がない。
    /// </summary>
    [Fact]
    public void V08_1_2_Equipartition_AndMaxwellBoltzmann()
    {
        double t = 300, gamma = 1e3, dt = 0.05 / gamma;
        var s = Scene(dt);
        s.Entities.Add(Gas(100000, 100, 1));
        s.Entities.Add(Bath(t, gamma));
        using var h = Run(s);
        h.StepFrames(200);
        double sum = 0;
        for (int k = 0; k < 20; k++) { h.StepFrames(20); sum += MeanKinetic(Em(h)); }
        double mean = sum / 20;
        Assert.Equal(1.5 * KB * t, mean, 1.5 * KB * t * 0.005);
        var v = Em(h).Sets.U;
        double vMax = 4 * Math.Sqrt(2 * KB * t / M);
        int bins = 30;
        var hist = ParticleStatistics.SpeedHistogram(v, bins, vMax);
        double chi = 0;
        for (int b = 0; b < bins; b++)
        {
            double e = v.Length * (ParticleStatistics.MaxwellBoltzmannCdf((b + 1) * vMax / bins, M, t, KB) - ParticleStatistics.MaxwellBoltzmannCdf(b * vMax / bins, M, t, KB));
            if (e >= 5) chi += (hist[b] - e) * (hist[b] - e) / e;
        }
        Assert.True(chi < 49.6, $"χ² = {chi:F1} (自由度 29、1% の棄却限界 49.6)");
        // エネルギーの収支: 運動エネルギーの増加 = 熱浴が与えた分
        Assert.Equal(Th(h).BathEnergy, Em(h).FieldWork, Math.Abs(Th(h).BathEnergy) * 1e-9);
    }

    /// <summary>V08-3: 鏡面の壁の箱の中の気体の圧力 (壁が受けた力積から) が pV = NkT (1%)。T は粒子の運動エネルギーから。</summary>
    [Fact]
    public void V08_3_IdealGas()
    {
        int n = 20000; double half = 5e-4, t = 300;
        double vth = Math.Sqrt(KB * t / M);
        var s = Scene(0.05 * half / vth);
        s.Entities.Add(Gas(n, t, half * 0.999));
        s.Entities.Add(Box(half, "specular"));
        using var h = Run(s);
        h.StepFrames(2000);
        double tk = 2 * MeanKinetic(Em(h)) / (3 * KB);
        Assert.Equal(t, tk, t * 0.02);   // 鏡面反射はエネルギーを保つ (初めの熱運動の標本の温度)
        double v = Math.Pow(2 * half, 3);
        Assert.Equal(n * KB * tk / v, Th(h).Pressure(0), n * KB * tk / v * 0.01);
        Assert.Equal(0, Th(h).WallEnergy, 1e-30);
        Assert.All(Em(h).Sets.X, x => Assert.True(Math.Abs(x.X) <= half && Math.Abs(x.Y) <= half && Math.Abs(x.Z) <= half));
    }

    /// <summary>壁の温度で出し直す壁: 100 K の気体が 400 K の壁の温度になる (2%)。</summary>
    [Fact]
    public void ThermalWalls_BringGasToWallTemperature()
    {
        int n = 20000; double half = 5e-4, tw = 400;
        double vth = Math.Sqrt(KB * tw / M);
        var s = Scene(0.05 * half / vth);
        s.Entities.Add(Gas(n, 100, half * 0.999));
        s.Entities.Add(Box(half, "thermal", tw));
        using var h = Run(s);
        h.StepFrames(3000);
        double sum = 0;
        for (int k = 0; k < 10; k++) { h.StepFrames(50); sum += 2 * MeanKinetic(Em(h)) / (3 * KB); }
        Assert.Equal(tw, sum / 10, tw * 0.02);
        Assert.Equal(Th(h).WallEnergy, Em(h).FieldWork, Math.Abs(Th(h).WallEnergy) * 1e-9);
    }

    /// <summary>V08-9: 摩擦 0 の熱浴は働かず (保存系と完全に同じ)、摩擦 → 0 で保存系に近づく (差は γ に比例)。</summary>
    [Fact]
    public void V08_9_ZeroFrictionLimit()
    {
        Vec3d[] Final(double? gamma)
        {
            var s = Scene(1e-7);
            s.Entities.Add(Gas(1000, 300, 1e-3));
            if (gamma is { } g) s.Entities.Add(Bath(300, g));
            using var h = Run(s);
            h.StepFrames(100);
            return [.. Em(h).Sets.X];
        }
        var x0 = Final(null);
        Assert.Equal(x0, Final(0));
        double D(Vec3d[] a) => a.Zip(x0).Max(p => (p.First - p.Second).Length);
        double d1 = D(Final(1e-2)), d2 = D(Final(1e-4));
        Assert.True(d1 > 0 && d2 < d1 * 0.1 * 1.5 && d2 > 0, $"差 {d1:E2} → {d2:E2}");
    }

    /// <summary>粒子群 (多体のモジュール) にも熱浴が働く: 重力のない 2,000 個が熱浴の温度になる (時間平均で 3%)。</summary>
    [Fact]
    public void Clouds_Thermalize()
    {
        var s = Scene(1e-4);
        s.Settings.GravitationalConstant = 0;
        var c = new EntityDocument { Id = new EntityId(1), Name = "粒子群" };
        c.SetComponent(ParticleCloudComponent.Name, new ParticleCloudComponent { Count = 2000, Distribution = "uniform", Scale = 1, TotalMass = 2000 * M, Velocities = "rest" });
        s.Entities.Add(c);
        s.Entities.Add(Bath(300, 500));
        using var h = new SimulationHost([new BodiesModule(), new StatisticalModule()]);
        h.Load(s);
        h.StepFrames(200);
        var b = (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue];
        double sum = 0;
        for (int k = 0; k < 20; k++) { h.StepFrames(20); sum += b.Clouds.V.Average(v => 0.5 * M * v.LengthSquared); }
        Assert.Equal(1.5 * KB * 300, sum / 20, 1.5 * KB * 300 * 0.03);
        Assert.NotEqual(SimStatus.Faulted, h.Status);
    }
}
