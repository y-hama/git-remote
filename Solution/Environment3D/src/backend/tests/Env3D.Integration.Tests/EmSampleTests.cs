using Env3D.Core.Scene;
using Env3D.Physics.Deformable.Bodies;
using Env3D.Physics.Electromagnetism;
using Env3D.Simulation.Control;

namespace Env3D.Integration.Tests;

/// <summary>S07 の電磁気のサンプルシーン (scripts/gen-samples.py で作る) が読めて、物理として期待どおりに動く。</summary>
[Collection(nameof(ClassicalSampleTests))]
public sealed class EmSampleTests
{
    private static (SimulationHost Host, EmState S) Open(string name, Action<SceneDocument>? edit = null)
    {
        var scene = SceneSerializer.Load(Path.Combine(SceneFileTests.SamplesDir(), name + ".e3scene"));
        edit?.Invoke(scene);
        var host = new SimulationHost([new BodiesModule(), new ElectromagnetismModule()]);
        host.Load(scene);
        Assert.NotEqual(SimStatus.Faulted, host.Status);
        return (host, (EmState)host.State!.Modules[ElectromagnetismModule.ModuleIdValue]);
    }

    /// <summary>サイクロトロン: 隙間を通るたびに加速され、10 周で運動エネルギーが 10 倍を超える。</summary>
    [Fact]
    public void Cyclotron_Accelerates()
    {
        var (h, s) = Open("サイクロトロン");
        using var _ = h;
        double u0 = s.Sets.U[0].Length;
        h.StepFrames(500);
        double ratio = Math.Pow(s.Sets.U[0].Length / u0, 2);
        Assert.True(ratio > 10, $"運動エネルギーの比 {ratio:G3}");
    }

    /// <summary>磁気ミラー: 往復の時間 (数 μs) を過ぎても、陽子の多くは両端のコイル (z = ±0.5 m) の間に閉じ込められている。一部は抜ける。</summary>
    [Fact]
    public void Mirror_TrapsMostProtons()
    {
        var (h, s) = Open("磁気ミラー");
        using var _ = h;
        h.StepFrames(500);   // 10 μs
        int inside = s.Sets.X.Count(x => Math.Abs(x.Z) < 0.5);
        Assert.True(inside > 0.3 * s.Sets.Count, $"閉じ込められた割合 {inside}/{s.Sets.Count}");
        Assert.True(inside < s.Sets.Count, "抜け出る陽子がない");
    }

    /// <summary>ラザフォード散乱: 原子核を通り過ぎた後、後ろ向きに跳ね返る α 粒子がある (正面衝突に近いもの)。</summary>
    [Fact]
    public void Rutherford_HasBackscattering()
    {
        var (h, s) = Open("ラザフォード散乱");
        using var _ = h;
        h.StepFrames(2500);
        int back = s.Sets.U.Count(u => u.X < 0);
        Assert.True(back > 0, "後ろに跳ね返る粒子がない");
        Assert.True(back < s.Sets.Count / 10, $"跳ね返りが多すぎる {back}");
    }

    /// <summary>
    /// プラズマ振動: ずらして放した電子の重心は、プラズマ周期の半分ほどで反対側に動く。
    /// テストの時間を抑えるため、粒子の数を 1,500 個ずつに減らす (密度は同じ割合で下がり、周期は約 0.26 μs)。
    /// </summary>
    [Fact]
    public void Plasma_Oscillates()
    {
        var (h, s) = Open("プラズマ振動", sc =>
        {
            foreach (var e in sc.Entities)
                if (e.GetComponent<Env3D.Physics.Electromagnetism.Particles.ParticleSetComponent>(Env3D.Physics.Electromagnetism.Particles.ParticleSetComponent.Name) is { } p)
                {
                    p.Count = 1500;
                    e.SetComponent(Env3D.Physics.Electromagnetism.Particles.ParticleSetComponent.Name, p);
                }
        });
        using var _ = h;
        var e = s.Sets.Items[1];
        double Cx() => Enumerable.Range(e.Start, e.Count).Average(i => s.Sets.X[i].X);
        double x0 = Cx();
        double min = x0;
        for (int k = 0; k < 40; k++) { h.StepFrames(5); min = Math.Min(min, Cx()); }
        Assert.True(min < -0.5 * x0, $"重心の最小 {min:G3} (最初 {x0:G3})");
    }
}
