using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Learning.Tests;

/// <summary>段階的な学習（D-267）。</summary>
public sealed class StagingTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    private static LearningSetup Load(string name)
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder!.FullName, "UniPhys.slnx")))
            folder = folder.Parent;
        return SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "learning", $"apply-quadruped-{name}.uniphys-learn.json"), out _).Learning!;
    }

    private UserWorld World(LearningSetup setup) => new(Accelerator, setup.Unit, setup.Code, setup.Properties, _ => null, _ => null, 4);

    private static PpoTrainer Trainer(Accelerator accelerator, UserWorld world, int seed) =>
        new(accelerator, world, new(Steps: 4, Seed: seed) { Policy = [16], Critic = [16] });

    private float[] Act(PpoTrainer trainer, float[] observation, int actions)
    {
        using var seen = Accelerator.Allocate1D(observation);
        using var to = Accelerator.Allocate1D<float>(actions);
        trainer.Decide(seen.View, to.View, 1);
        Accelerator.Synchronize();
        return to.GetAsArray1D();
    }

    /// <summary>後の段階で値を足しても、引き継いだ直後の動きは前の段階と同じ。</summary>
    [Theory]
    [InlineData("1-walk", "2-steer", 35, 37)]
    [InlineData("2-steer", "3-avoid", 37, 69)]
    public void 値を後ろに足した段階へ引き継ぐと初めの動きは変わらない(string from, string to, int before, int after)
    {
        var (old, next) = (Load(from), Load(to));
        using var first = World(old);
        using var teacher = Trainer(Accelerator, first, 1);
        teacher.Learn();
        var (weights, statistics) = teacher.Export();

        using var second = World(next);
        Assert.Equal((before, after), (first.Observations, second.Observations));
        using var student = Trainer(Accelerator, second, 2);
        Staging.Continue(student, second, Accelerator, new(old, weights, statistics), _ => null);

        var seen = Enumerable.Range(0, after).Select(i => 0.1f * (i % 7)).ToArray();
        // 足し算の順で、丸めの分だけ違うことがある。
        Assert.All(Act(teacher, seen[..before], first.Actions).Zip(Act(student, seen, second.Actions)), p => Assert.Equal(p.First, p.Second, 1e-5f));

        // 初めの数回は、方策を変えない。
        var carried = student.Export().Weights;
        for (var i = 0; i < PpoTrainer.Warmup; i++)
            student.Learn();
        Assert.Equal(carried, student.Export().Weights);
        student.Learn();
        Assert.NotEqual(carried, student.Export().Weights);
    }

    [Fact]
    public void 値が減る段階へは引き継げない()
    {
        var (steer, walk) = (Load("2-steer"), Load("1-walk"));
        using var first = World(steer);
        using var teacher = Trainer(Accelerator, first, 1);
        var (weights, statistics) = teacher.Export();

        using var second = World(walk);
        using var student = Trainer(Accelerator, second, 1);
        var e = Assert.Throws<UserCodeException>(() => Staging.Continue(student, second, Accelerator, new(steer, weights, statistics), _ => null));
        Assert.Contains("方策に見せる値が減っています", e.Message);
    }
}
