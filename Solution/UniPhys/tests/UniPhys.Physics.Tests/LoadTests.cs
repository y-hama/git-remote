using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>外から働かせ続ける力（<see cref="SceneWorld.Load"/>）。</summary>
public sealed class LoadTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    private static (Scene Scene, Guid Boat) Boat()
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder!.FullName, "UniPhys.slnx")))
            folder = folder.Parent;
        var unit = SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "learning", "push-boat.uniphys-learn.json"), out _).Learning!.Unit;
        return (unit, unit.InTreeOrder().OfType<SceneObject>().Single(o => o.Code == "Boat").Id);
    }

    [Fact]
    public void 力を受けた物は運動の法則どおりに動き_出入りした分を数えて保存則が合う()
    {
        var (scene, boat) = Boat();
        // 重力も水も空気も無い所に、舟だけを置く。
        scene = SceneEditor.Apply(scene, new SceneEdit.Delete([.. scene.InTreeOrder().OfType<SceneObject>().Where(o => o.Trait(TraitKeys.Dynamics) is not null && o.Id != boat).Select(o => o.Id)])).Scene with { Gravity = default, Medium = Medium.Vacuum };
        using var world = new SceneWorld(scene, Accelerator, _ => null);
        var from = world.Look().Poses[boat].Position;
        var mass = world.Look().Bodies[boat].Mass;
        world.Load(boat, new(2, 0, 0), new(0, 0, 0.01));
        var time = 0.0;
        for (; time < 0.5; time += world.TimeStep)
            world.Step();
        var view = world.Look();
        var expected = 2 / mass * time * time / 2;
        // 一定の力とトルクは、理論の式と丸め誤差の範囲で一致する。慣性モーメントは直方体の式。
        Assert.InRange(view.Poses[boat].Position.X - from.X, expected * (1 - 1e-6), expected * (1 + 1e-6));
        var turned = view.Poses[boat].Rotation.Rotate(Vector3D.UnitX);
        var angle = 0.01 / (mass * (0.32 * 0.32 + 0.2 * 0.2) / 12) * time * time / 2;
        Assert.InRange(Math.Atan2(turned.Y, turned.X), angle * (1 - 1e-3), angle * (1 + 1e-3));
        Assert.InRange(view.Total.MomentumError, 0, 1e-6);
        Assert.InRange(view.Total.AngularMomentumError, 0, 1e-2);
        Assert.InRange(view.Total.EnergyError, -1e-3, 1e-3);
        // 力をやめると、速さは変わらない。
        world.Load(boat, default, default);
        var speed = view.Bodies[boat].Velocity.X;
        for (var i = 0; i < 10; i++)
            world.Step();
        Assert.Equal(speed, world.Look().Bodies[boat].Velocity.X, 1e-9);
    }

    [Fact]
    public void 水の中で力を加えても_与えた仕事と運動量は帳簿に入る()
    {
        var (scene, boat) = Boat();
        using var still = new SceneWorld(scene, Accelerator, _ => null);
        using var pushed = new SceneWorld(scene, Accelerator, _ => null);
        pushed.Load(boat, new(1.5, 0, 0), default);
        for (var time = 0.0; time < 0.5; time += pushed.TimeStep)
        {
            still.Step();
            pushed.Step();
        }
        var (a, b) = (still.Look().Total, pushed.Look().Total);
        Console.WriteLine($"still: {a}\npushed: {b}");
        Assert.True(b.Exchange!.ReceivedEnergy > a.Exchange!.ReceivedEnergy, $"{a.Exchange} / {b.Exchange}");
        Assert.InRange(Math.Abs(b.EnergyError), 0, Math.Abs(a.EnergyError) + 0.02);
        Assert.InRange(b.MomentumError, 0, a.MomentumError + 0.02);
    }

    [Fact]
    public void 動かない物には力を加えられない()
    {
        var (scene, _) = Boat();
        using var world = new SceneWorld(scene, Accelerator, _ => null);
        var floor = scene.InTreeOrder().OfType<SceneObject>().Single(o => o.Code == "Floor").Id;
        Assert.False(world.Loadable(floor));
        Assert.Throws<InvalidOperationException>(() => world.Load(floor, new(1, 0, 0), default));
    }
}
