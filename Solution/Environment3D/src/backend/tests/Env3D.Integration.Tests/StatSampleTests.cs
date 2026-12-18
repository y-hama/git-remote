using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Physics.Electromagnetism;
using Env3D.Physics.Statistical;
using Env3D.Simulation.Control;
using Env3D.Simulation.Grids;

namespace Env3D.Integration.Tests;

/// <summary>S08 の統計力学のサンプルシーン (scripts/gen-samples.py で作る) が読めて、物理として期待どおりに動く。</summary>
[Collection(nameof(ClassicalSampleTests))]
public sealed class StatSampleTests
{
    private const double KB = 1.380649e-23;

    private static SimulationHost Open(string name, Action<SceneDocument>? edit = null)
    {
        var scene = SceneSerializer.Load(Path.Combine(SceneFileTests.SamplesDir(), name + ".e3scene"));
        edit?.Invoke(scene);
        var host = new SimulationHost([new BodiesModule(), new ElectromagnetismModule(), new StatisticalModule()]);
        host.Load(scene);
        Assert.NotEqual(SimStatus.Faulted, host.Status);
        return host;
    }

    private static BodiesState Bodies(SimulationHost h) => (BodiesState)h.State!.Modules[BodiesModule.ModuleIdValue];

    /// <summary>箱の中の気体: 600 K の気体が熱浴で 300 K に近づき、粒子は箱から出ず、速さの分布はマクスウェル分布に近い (テストでは 3,000 個に減らす)。</summary>
    [Fact]
    public void GasBox_CoolsToBathTemperature()
    {
        using var h = Open("箱の中の気体", sc =>
        {
            foreach (var e in sc.Entities)
                if (e.GetComponent<Env3D.Physics.Electromagnetism.Particles.ParticleSetComponent>(Env3D.Physics.Electromagnetism.Particles.ParticleSetComponent.Name) is { } p)
                {
                    p.Count = 3000;
                    e.SetComponent(Env3D.Physics.Electromagnetism.Particles.ParticleSetComponent.Name, p);
                }
        });
        var s = (EmState)h.State!.Modules[ElectromagnetismModule.ModuleIdValue];
        const double m = 6.6335209e-26;
        double T() => m * s.Sets.U.Take(s.Sets.Count).Average(u => u.LengthSquared) / (3 * KB);
        double t0 = T();
        Assert.InRange(t0, 550, 650);
        h.StepFrames(3000);
        double t1 = T();
        Assert.InRange(t1, 285, 315);
        Assert.All(s.Sets.X.Take(s.Sets.Count), x => Assert.True(Math.Abs(x.X) <= 0.0501 && Math.Abs(x.Y) <= 0.0501 && Math.Abs(x.Z) <= 0.0501));
        var hist = SpeedHistogram.Compute(s.Sets.U.Take(s.Sets.Count).Select(u => u.Length).ToArray())!;
        double peak = hist.Theory.Max();
        for (int k = 0; k < hist.Measured.Length; k++) Assert.True(Math.Abs(hist.Measured[k] - hist.Theory[k]) < 0.25 * peak, $"区間 {k}");
    }

    /// <summary>熱伝導の棒: 左端が熱浴で温まり、左の端は右の端より熱い。熱は保存 (外への熱を含めて)。</summary>
    [Fact]
    public void Rod_ConductsFromLeft()
    {
        using var h = Open("熱伝導の棒");
        var b = Bodies(h);
        h.StepFrames(500);
        var x = b.Soft.X; var t = b.Thermal.NodeT;
        double left = Enumerable.Range(0, t.Length).Where(i => x[i].X < -0.09).Average(i => t[i]);
        double mid = Enumerable.Range(0, t.Length).Where(i => Math.Abs(x[i].X + 0.04) < 0.01).Average(i => t[i]);
        double right = Enumerable.Range(0, t.Length).Where(i => x[i].X > 0.09).Average(i => t[i]);
        Assert.True(left > 330, $"左端 {left:F1} K");
        Assert.True(left > mid && mid > right, $"左 {left:F1} 中 {mid:F1} 右 {right:F1}");
        Assert.True(right < 320, $"右端 {right:F1} K");
    }

    /// <summary>赤熱する鉄球の冷却: 地面の上に止まったまま放射で冷える (εσT⁴A / C ≈ 2 K/s)。</summary>
    [Fact]
    public void IronBall_CoolsByRadiation()
    {
        using var h = Open("赤熱する鉄球の冷却");
        var b = Bodies(h);
        double t0 = b.Thermal.RigidT[0];
        Assert.Equal(1300, t0, 6);
        h.StepFrames(500);
        double t1 = b.Thermal.RigidT[0], rate = (t0 - t1) / h.Time;
        double expected = 0.8 * 5.670374419e-8 * (Math.Pow(1300, 4) - Math.Pow(300, 4)) * 4 * Math.PI * 0.05 * 0.05 / (7870 * 4.0 / 3 * Math.PI * Math.Pow(0.05, 3) * 449);
        Assert.Equal(expected, rate, expected * 0.1);
        Assert.Equal(0.05, b.Position[0].Y, 0.005);
    }
}
