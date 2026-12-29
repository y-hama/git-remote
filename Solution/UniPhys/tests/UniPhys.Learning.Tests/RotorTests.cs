using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Learning.Tests;

/// <summary>回る羽根（actions.Rotor）を、理論の値と比べる。scenes/learning/flyer.uniphys-learn.json のドローンを使う。</summary>
public sealed class RotorTests : IDisposable
{
    private const double g = 9.80665;
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    private static LearningSetup Load()
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder!.FullName, "UniPhys.slnx")))
            folder = folder.Parent;
        return SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "learning", "flyer.uniphys-learn.json"), out _).Learning!;
    }

    /// <summary>4つの羽根に同じ指示を出し続けて、seconds 秒後の上向きの速さを返す。</summary>
    private double Rise(double total, double seconds, double height = 1, bool vacuum = false)
    {
        var setup = Load();
        var unit = setup.Unit with { Medium = vacuum ? Medium.Vacuum : Medium.Air };
        var drone = unit.Nodes.Values.OfType<SceneGroup>().Single();
        unit = unit with { Nodes = unit.Nodes.SetItem(drone.Id, drone with { Pose = drone.Pose with { Position = new(0, 0, height) } }) };
        using var world = new UserWorld(Accelerator, unit, setup.Code, setup.Properties, _ => null, _ => null, 1, free: true);
        using var actions = Accelerator.Allocate1D<float>(4);
        using var rewards = Accelerator.Allocate1D<float>(1);
        using var ends = Accelerator.Allocate1D<int>(1);
        var value = (float)(total / 4 / 3 * 2 - 1);
        actions.CopyFromCPU([value, value, value, value]);
        var from = 0.0;
        var steps = (int)Math.Round(seconds * 48);
        for (var i = 0; i < steps; i++)
        {
            if (i == steps - 1)
                from = world.Posture().Center.Z;
            world.Act(actions.View, rewards.View, ends.View);
        }
        return (world.Posture().Center.Z - from) * 48;
    }

    [Fact]
    public void 重さと同じ推力で浮き続け_地面の近くでは推力が増え_真空では出ない()
    {
        // 重さは、真空で落ちる速さから確かめる（羽根は空気が無いと推力を出さない）。
        Assert.InRange(Rise(6, 0.25, vacuum: true), -g * 0.25 * 1.05, -g * 0.25 * 0.95);
        var weight = Mass() * g;
        Assert.InRange(Math.Abs(Rise(weight, 0.5)), 0, 0.03);
        // 羽根の高さが半径（0.1016 m）の所では、Cheeseman & Bennett の式で推力が 1/(1 − 1/16) 倍。羽根は重心の約 4 cm 上。
        const double radius = 0.1016;
        var factor = 1 / (1 - Math.Pow(radius / (4 * 2 * radius), 2));
        var lift = Rise(weight, 0.125, height: 2 * radius - 0.035);
        Assert.InRange(lift / 0.125, 0.6 * (factor - 1) * g, 1.2 * (factor - 1) * g);
    }

    [Fact]
    public void 上昇すると推力が減り_速さに上限ができる()
    {
        // 推力を重さの 1.5 倍にすると、推力が減らなければ 2 秒で約 10 m/s。流れに押される分で、ずっと遅くなる。
        var speed = Rise(1.5 * Mass() * g, 2);
        Assert.InRange(speed, 1, 6);
    }

    private static double Mass()
    {
        var unit = Load().Unit;
        return unit.Nodes.Values.OfType<SceneObject>().Where(o => o.Trait(TraitKeys.Dynamics)?.Text("model") == "rigid").Sum(o =>
        {
            var shape = o.Trait(TraitKeys.Shape)!;
            var size = ((PropertyValue.Vector)shape.Values["size"]).Value;
            var volume = shape.Text("kind") == "box" ? size.X * size.Y * size.Z : Math.PI * Math.Pow(shape.Real("radius"), 2) * shape.Real("height");
            return volume * o.Trait(TraitKeys.Dynamics)!.Real("density");
        });
    }
}
