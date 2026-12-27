using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Learning.Tests;

/// <summary>条件で動く物があるユニットで学ぶ。</summary>
public sealed class SceneRuleLearningTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    [Fact]
    public void 照明が学ぶ体から離れて動き学習を進められる()
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder!.FullName, "UniPhys.slnx")))
            folder = folder.Parent;
        var setup = SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "learning", "light-walk.uniphys-learn.json"), out _).Learning!;
        var scene = setup.Unit;
        var light = scene.Nodes.Values.Single(n => n.Name == "目標の明かり");
        var robot = scene.Nodes.Values.OfType<SceneGroup>().Single(g => g.Parent is null);
        SceneEdit[] edits =
        [
            new SceneEdit.AddTrait(light.Id, TraitKeys.Motion),
            new SceneEdit.SetProperty(light.Id, TraitKeys.Motion, "target", new PropertyValue.Reference(robot.Id)),
            new SceneEdit.SetProperty(light.Id, TraitKeys.Motion, "gap", new PropertyValue.Real(1.5)),
        ];
        foreach (var edit in edits)
            scene = SceneEditor.Apply(scene, edit).Scene;
        using var world = new UserWorld(Accelerator, scene, setup.Code, setup.Properties, _ => null, _ => null, 8);
        using var seen = Accelerator.Allocate1D<float>(8 * world.Observations);
        using var states = Accelerator.Allocate1D<float>(8 * world.States);
        using var trainer = new PpoTrainer(Accelerator, world, new(Steps: 32) { Policy = [16], Critic = [16] });
        trainer.Learn();
        Assert.True(double.IsFinite(trainer.Read().Reward));
        world.Observe(seen.View, states.View);
        Accelerator.Synchronize();
        var at = world.Poses().First(p => p.Id == light.Id).Pose.Position;
        // 1.5 m の距離に寄っていく。
        Assert.NotEqual(scene.WorldPose(light.Id).Position, at);
    }
}
