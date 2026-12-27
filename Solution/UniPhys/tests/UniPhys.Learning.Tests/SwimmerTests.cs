using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Learning.Tests;

/// <summary>水中を泳ぐ学習ユニット（scenes/learning/swimmer.uniphys-learn.json）。</summary>
public sealed class SwimmerTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    private static LearningSetup Load()
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder!.FullName, "UniPhys.slnx")))
            folder = folder.Parent;
        return SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "learning", "swimmer.uniphys-learn.json"), out _).Learning!;
    }

    private UserWorld World(LearningSetup setup, int worlds, bool fluid) =>
        new(Accelerator, setup.Unit, setup.Code, setup.Properties, _ => null, _ => null, worlds, free: fluid, fluid: fluid);

    [Fact]
    public void 式の水で学習を1回進められる()
    {
        var setup = Load();
        using var world = World(setup, 8, false);
        Assert.Equal(2, world.Actions);
        using var trainer = new PpoTrainer(Accelerator, world, new(Steps: 8) { Policy = [16], Critic = [16] });
        trainer.Learn();
        Assert.True(double.IsFinite(trainer.Read().Reward));
    }

    /// <summary>尾を同じように振った時の、実際の流体と式の水の動きを比べて記録する。</summary>
    [Fact]
    public void 実際の流体と式の水の両方で泳ぐ動きを解ける()
    {
        var setup = Load();
        using var formula = new UserWorld(Accelerator, setup.Unit, setup.Code, setup.Properties, _ => null, _ => null, 1, free: true);
        using var real = World(setup, 1, true);
        Assert.True(formula.Wet);
        var steps = 0;
        using var actions = Accelerator.Allocate1D<float>(2);
        using var rewards = Accelerator.Allocate1D<float>(1);
        using var ends = Accelerator.Allocate1D<int>(1);
        var watch = System.Diagnostics.Stopwatch.StartNew();
        for (; steps < 60 && watch.Elapsed.TotalSeconds < 12; steps++)
        {
            var t = steps * 0.05;
            actions.CopyFromCPU([(float)Math.Sin(6.28 * t), (float)Math.Sin(6.28 * t - 1.5)]);
            foreach (var world in new[] { formula, real })
                world.Act(actions.View, rewards.View, ends.View);
            var (a, _) = formula.Posture();
            var (b, _) = real.Posture();
            if (steps % 5 == 4)
                Console.WriteLine($"t={t + 0.05:F2} formula={a.X:F3},{a.Y:F3},{a.Z:F3} fluid={b.X:F3},{b.Y:F3},{b.Z:F3} wall={watch.Elapsed.TotalSeconds:F1}");
            Assert.True(double.IsFinite(a.X) && double.IsFinite(b.X));
        }
    }
}
