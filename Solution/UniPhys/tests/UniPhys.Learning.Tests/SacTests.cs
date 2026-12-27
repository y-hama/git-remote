using ILGPU.Runtime;
using UniPhys.Compute;
using Sliding = UniPhys.Learning.Tests.PpoTests.Sliding;

namespace UniPhys.Learning.Tests;

public sealed class SacTests : IDisposable
{
    private readonly ComputeDevices devices = new();
    private Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    /// <summary>SAC の行動は −1〜1 なので、最適な押し方の力が出せる大きさを掛ける。</summary>
    private const float Reach = 5;

    private static SacSettings Small(int seed) => new(Steps: 8, Updates: 8, Batch: 128, Memory: 20_000, Discount: Sliding.Discount, Rate: 2e-3, Start: 500, Seed: seed)
    {
        Policy = [32, 32], Critic = [32, 32],
    };

    private double Own(SacTrainer trainer)
    {
        using var observation = Accelerator.Allocate1D<float>(128);
        using var action = Accelerator.Allocate1D<float>(64);
        return PpoTests.Cost((x, v) =>
        {
            observation.CopyFromCPU(x.Zip(v, (a, b) => new[] { (float)a, (float)b }).SelectMany(p => p).ToArray());
            trainer.Decide(observation.View, action.View, 64);
            return [.. action.GetAsArray1D().Select(a => (double)a * Reach)];
        });
    }

    /// <summary>正確に分かっている最適な答えに近づく（docs/plan/M10.md の L-3）。</summary>
    [Fact]
    public void Learns_the_known_best_way_to_stop()
    {
        using var world = new Sliding(64, Reach);
        using var trainer = new SacTrainer(Accelerator, world, Small(1));
        for (var i = 0; i < 100; i++)
            trainer.Learn();
        var (a, b) = PpoTests.Optimal();
        var best = PpoTests.Cost((x, v) => [.. x.Zip(v, (p, q) => -(a * p + b * q))]);
        var ratio = Own(trainer) / best;
        Assert.True(ratio is >= 1 and <= 1.1, $"最適の {ratio:F3} 倍、{trainer.Read()}");
    }

    [Fact]
    public void Same_seed_gives_the_same_weights()
    {
        float[] Run()
        {
            using var world = new Sliding(64, Reach);
            using var trainer = new SacTrainer(Accelerator, world, Small(3));
            for (var i = 0; i < 4; i++)
                trainer.Learn();
            return trainer.Export().Weights;
        }
        var first = Run();
        Assert.Equal(first, Run());
        Assert.All(first, w => Assert.True(float.IsFinite(w)));
    }

    /// <summary>引き継いだ直後は、方策を変えず、評価の網だけを学ぶ。</summary>
    [Fact]
    public void Continued_policy_is_held_at_first()
    {
        using var world = new Sliding(64, Reach);
        using var first = new SacTrainer(Accelerator, world, Small(1));
        for (var i = 0; i < 6; i++)
            first.Learn();
        var learned = first.Export();
        using var next = new SacTrainer(Accelerator, new Sliding(64, Reach), Small(2));
        next.Continue(learned);
        for (var i = 0; i < SacTrainer.Warmup; i++)
            next.Learn();
        Assert.Equal(learned.Weights, next.Export().Weights);
        Assert.True(next.Updates > 0);
        next.Learn();
        Assert.NotEqual(learned.Weights, next.Export().Weights);
    }
}
