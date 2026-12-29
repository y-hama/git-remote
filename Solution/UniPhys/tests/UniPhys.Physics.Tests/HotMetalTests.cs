using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>材質の表の温度の値が、弾性体の動きに使われる。鋼の円柱を床へ 60 m/s でぶつけ（テイラー衝撃）、つぶれ方を比べる。</summary>
public sealed class HotMetalTests(Xunit.Abstractions.ITestOutputHelper output) : IDisposable
{
    private const double Radius = 0.008, Length = 0.05, Speed = 60;
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    [Fact]
    public void Hot_steel_is_flattened_more_than_cold_steel()
    {
        var (cold, hot) = (Hit(293.15), Hit(873.15));
        // テイラーの近似（硬化なし）: 残る長さの割合は exp(−ρv²/2σy)。
        double Taylor(double yield) => Math.Exp(-7850 * Speed * Speed / (2 * yield));
        output.WriteLine($"残った長さ: 20 °C {cold:P1}（近似 {Taylor(250e6):P1}）、600 °C {hot:P1}（近似 {Taylor(116e6):P1}）");
        Assert.InRange(cold, 0.93, 0.99);
        Assert.InRange(hot, 0.86, 0.95);
        Assert.True(hot < cold - 0.02);
    }

    /// <summary>ぶつけた後の長さの割合。</summary>
    private double Hit(double temperature)
    {
        var scene = Scene.Create();
        void Edit(params SceneEdit[] edits) => scene = SceneEditor.Apply(scene, new SceneEdit.Batch([.. edits])).Scene;
        Guid Add(string kind, Vector3D at, string model)
        {
            var id = Guid.NewGuid();
            Edit(new SceneEdit.AddObject(id, kind + scene.Nodes.Count, null, [TraitKeys.Shape, TraitKeys.Dynamics]), new SceneEdit.SetPose(id, new(at, QuaternionD.Identity)),
                new SceneEdit.SetProperty(id, TraitKeys.Shape, "kind", new PropertyValue.Text(kind)),
                new SceneEdit.SetProperty(id, TraitKeys.Dynamics, "model", new PropertyValue.Text(model)));
            return id;
        }
        Edit(new SceneEdit.SetGravity(default));
        var floor = Add("box", new(0, 0, -0.01), "fixed");
        Edit(new SceneEdit.SetProperty(floor, TraitKeys.Shape, "size", new PropertyValue.Vector(new(0.08, 0.08, 0.02))));
        var bar = Add("cylinder", new(0, 0, Length / 2 + 0.001), "elastic");
        Edit(new SceneEdit.SetProperty(bar, TraitKeys.Shape, "radius", new PropertyValue.Real(Radius)),
            new SceneEdit.SetProperty(bar, TraitKeys.Shape, "height", new PropertyValue.Real(Length)),
            new SceneEdit.SetProperty(bar, TraitKeys.Dynamics, "velocity", new PropertyValue.Vector(new(0, 0, -Speed))),
            new SceneEdit.AddTrait(bar, TraitKeys.Heat),
            new SceneEdit.SetProperty(bar, TraitKeys.Heat, "temperature", new PropertyValue.Real(temperature)),
            new SceneEdit.SetProperty(bar, TraitKeys.Dynamics, "material", new PropertyValue.Text("steel")));
        using var world = new SceneWorld(scene, devices.AcceleratorFor(DeviceRole.Physics), _ => null, new(3, 20_000, HeatCells: 500));
        for (var n = 0; n * world.TimeStep < 0.0003; n++)
            world.Step();
        Assert.Null(world.Halt);
        var look = world.Look();
        var z = look.Surfaces[bar].Vertices.Select(v => (double)v.Z).ToArray();
        return (z.Max() - z.Min()) / Length;
    }
}
