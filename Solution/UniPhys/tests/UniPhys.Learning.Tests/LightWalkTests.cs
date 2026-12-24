using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Learning.Tests;

/// <summary>明るい方へ歩く学習ユニット（scenes/learning/light-walk.uniphys-learn.json）。</summary>
public sealed class LightWalkTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    private static LearningSetup Load()
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder!.FullName, "UniPhys.slnx")))
            folder = folder.Parent;
        return SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "learning", "light-walk.uniphys-learn.json"), out _).Learning!;
    }

    private UserWorld World(Scene unit, string code, LearningProperties properties, int worlds) => new(Accelerator, unit, code, properties, _ => null, _ => null, worlds);

    /// <summary>明かりをどこに置いても、そちらを向く目が最も明るい。</summary>
    [Theory]
    [InlineData(3, 0, 0)]
    [InlineData(0, 3, 1)]
    [InlineData(-3, 0, 2)]
    [InlineData(0, -3, 3)]
    public void 明かりのある側の目が最も明るい(double x, double y, int expected)
    {
        var setup = Load();
        var light = setup.Unit.Nodes.Values.Single(n => n.Name == "目標の明かり");
        var unit = setup.Unit with { Nodes = setup.Unit.Nodes.SetItem(light.Id, light with { Pose = light.Pose with { Position = new(x, y, 1.2) } }) };
        // 向きと関節のばらつきを止めて、ロボットが +X を向いた状態で調べる。
        var code = setup.Code.Replace("joint: 0.1f, turn: 3.1416f", "joint: 0f");
        Assert.NotEqual(setup.Code, code);
        using var world = World(unit, code, setup.Properties, 1);
        var (_, features) = world.Look();
        var eyes = features.Select(f => f.Sum()).ToList();
        Assert.Equal(expected, eyes.IndexOf(eyes.Max()));
    }

    [Fact]
    public void 始まりの向きがばらつき学習を1回進められる()
    {
        var setup = Load();
        using var world = World(setup.Unit, setup.Code, setup.Properties, 8);
        Assert.Equal(39, world.Observations);
        Assert.Equal(8, world.Actions);
        using var seen = Accelerator.Allocate1D<float>(8 * world.Observations);
        using var states = Accelerator.Allocate1D<float>(8 * world.States);
        world.Observe(seen.View, states.View);
        Accelerator.Synchronize();
        var values = seen.GetAsArray1D();
        // 前の目の明るさ（左右の和）は、向きがばらつくので世界ごとに違う。
        var front = Enumerable.Range(0, 8).Select(w => values[w * world.Observations] + values[w * world.Observations + 1]).ToList();
        Assert.True(front.Max() - front.Min() > 0.1f);
        using var trainer = new PpoTrainer(Accelerator, world, new(Steps: 8) { Policy = [16], Critic = [16] });
        trainer.Learn();
        Assert.True(double.IsFinite(trainer.Read().Reward));
    }
}
