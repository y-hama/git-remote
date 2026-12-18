using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Physics.Statistical;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;
using Xunit.Abstractions;

namespace Env3D.Validation.Tests.Statistical;

/// <summary>熱膨張 (設計 08 §6、S08-T05)。</summary>
public sealed class ThermalExpansionTests(ITestOutputHelper output)
{
    private const double L = 1.0, Half = 0.05, T0 = 300, TBath = 400;

    private static SceneDocument Rod(double alpha)
    {
        var s = new SceneDocument();
        s.Settings.Gravity = Vec3d.Zero;
        s.Settings.BaseDt = 1.0 / 60;
        var rod = new EntityDocument { Id = new EntityId(1), Name = "棒" };
        rod.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(L / 2, Half, Half) });
        rod.SetComponent(CommonComponents.PhysicalMaterial, new PhysicalMaterialComponent
        {
            Density = 1000, SpecificHeat = 100, ThermalConductivity = 50, InitialTemperature = T0, YoungModulus = 1e7, PoissonRatio = 0.3,
            Emissivity = 0, ThermalExpansion = alpha,
        });
        rod.SetComponent(BodyComponent.Name, new BodyComponent { Kind = "deformable", Resolution = 10, Damping = 20 });
        s.Entities.Add(rod);
        // 周りの空気 (熱浴の熱伝達) で棒全体を 400 K にする
        var air = new EntityDocument { Id = new EntityId(2), Name = "空気" };
        air.SetComponent(HeatBathComponent.Name, new HeatBathComponent { Temperature = TBath, Friction = 0, HeatTransfer = 1e4 });
        s.Entities.Add(air);
        return s;
    }

    private static double Length(SoftBodies soft) => soft.X.Max(x => x.X) - soft.X.Min(x => x.X);

    /// <summary>
    /// V08-7: 線膨張係数 α = 1e-4 の棒 (長さ 1 m) を 300 K から 400 K にすると、長さが α L ΔT = 1 cm 伸びる (1%)。
    /// 断面も同じ割合で広がる (等方)。温度が戻れば元の長さ。α = 0 なら伸びない。
    /// </summary>
    [Fact]
    public void V08_7_RodElongation()
    {
        double alpha = 1e-4;
        using var host = new SimulationHost([new BodiesModule(), new StatisticalModule()]);
        host.Load(Rod(alpha));
        Assert.NotEqual(SimStatus.Faulted, host.Status);
        var b = (BodiesState)host.State!.Modules[BodiesModule.ModuleIdValue];
        double l0 = Length(b.Soft), w0 = b.Soft.X.Max(x => x.Y) - b.Soft.X.Min(x => x.Y);
        host.StepFrames(1200);
        double tMean = b.Thermal.NodeT.Average();
        Assert.Equal(TBath, tMean, 0.01);
        double dl = Length(b.Soft) - l0, expect = alpha * l0 * (tMean - T0);
        output.WriteLine($"伸び {dl * 1e3:F4} mm (α L ΔT = {expect * 1e3:F4} mm)");
        Assert.Equal(expect, dl, Math.Abs(expect) * 0.01);
        double dw = b.Soft.X.Max(x => x.Y) - b.Soft.X.Min(x => x.Y) - w0;
        Assert.Equal(alpha * w0 * (tMean - T0), dw, alpha * w0 * 100 * 0.02);
        Assert.Equal(1 + alpha * (TBath - T0), b.Soft.RestScale.Average(), 1e-5);
        Assert.Equal(SimStatus.Paused, host.Status);
    }

    [Fact]
    public void NoExpansion_WhenAlphaIsZero()
    {
        using var host = new SimulationHost([new BodiesModule(), new StatisticalModule()]);
        host.Load(Rod(0));
        var b = (BodiesState)host.State!.Modules[BodiesModule.ModuleIdValue];
        double l0 = Length(b.Soft);
        host.StepFrames(120);
        Assert.Equal(l0, Length(b.Soft), 1e-6);
        Assert.Empty(b.Soft.RestScale);
    }

    /// <summary>エネルギーの収支: 静止形状を変えた分の弾性エネルギーは外からの仕事に数えるので、収支の監視量は小さいまま。</summary>
    [Fact]
    public void EnergyBalance_StaysSmall()
    {
        using var host = new SimulationHost([new BodiesModule(), new StatisticalModule()]);
        var m = new InvariantMonitor(host, new DiagnosticsHub());
        host.Load(Rod(1e-4));
        host.StepFrames(120);
        foreach (var key in new[] { "deformable.energyBalance", "stat.energyBalance" })
        {
            var t = m.Tracks.Single(x => x.Invariant.Key == key);
            output.WriteLine($"{key} の誤差の最大 {t.MaxError:E2}");
            Assert.True(t.MaxError < 1e-3, $"{t.MaxError:E2}");
        }
    }
}
