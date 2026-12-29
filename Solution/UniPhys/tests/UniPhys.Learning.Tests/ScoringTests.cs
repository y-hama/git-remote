using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Learning.Tests;

/// <summary>採点（Reward）で読む速度は、判断の区切りの間の平均。</summary>
public sealed class ScoringTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    [Fact]
    public void 採点の速度は区切りの間の平均で観測の速度は今の値()
    {
        var accelerator = devices.AcceleratorFor(DeviceRole.Physics);
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder!.FullName, "UniPhys.slnx")))
            folder = folder.Parent;
        var setup = SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "learning", "swimmer.uniphys-learn.json"), out _).Learning!;
        // 水の無い所で、頭だけを落とす。重力だけなので、速度は時間に比例する。
        var scene = setup.Unit;
        var water = scene.Nodes.Values.Single(n => n.Name == "水").Id;
        scene = SceneEditor.Apply(scene, new SceneEdit.Delete([water])).Scene;
        scene = scene with { Medium = scene.Medium! with { Kind = MediumKind.Vacuum } };
        const string code = """
            static void Setup(Setup s) => s.Angle("Neck", reach: 0.1f, most: 4);
            static void Observe(Unit u, ref Observation o) => o.Add(u.Body("Head").Velocity.Z);
            static float Reward(Unit u) => u.Body("Head").Velocity.Z;
            static bool Done(Unit u) => false;
            """;
        var properties = setup.Properties with { TrialTime = 100 };
        using var world = new UserWorld(accelerator, scene, code, properties, _ => null, _ => null, 1, free: false);
        using var actions = accelerator.Allocate1D<float>(1);
        using var rewards = accelerator.Allocate1D<float>(1);
        using var ends = accelerator.Allocate1D<int>(1);
        using var observed = accelerator.Allocate1D<float>(world.Observations);
        using var states = accelerator.Allocate1D<float>(world.States);
        actions.MemSetToZero();
        world.Act(actions.View, rewards.View, ends.View);
        var first = rewards.GetAsArray1D()[0];
        world.Act(actions.View, rewards.View, ends.View);
        var second = rewards.GetAsArray1D()[0];
        world.Observe(observed.View, states.View);
        var now = observed.GetAsArray1D()[0];
        // 2回目の区切りの平均は、区切りの終わりの値より、区切りの長さの半分の分だけ遅い。
        var span = (first - second) / 9.80665f;
        Assert.InRange(span, 0.01f, 0.5f);
        Assert.InRange(now - second, -9.80665f * span * 0.65f, -9.80665f * span * 0.35f);
    }
}
