using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Tests;

/// <summary>シーンの「磁場を持つ気体」。</summary>
public sealed class PlasmaWorldTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private static (Scene Scene, SceneObject Node) Sheet(params (string Key, PropertyValue Value)[] settings)
    {
        var id = Guid.NewGuid();
        var scene = SceneEditor.Apply(Scene.Create(SceneScale.Macro), new SceneEdit.Batch([new SceneEdit.AddObject(id, "気体", null, [TraitKeys.Plasma]), new SceneEdit.SetProperty(id, TraitKeys.Plasma, "grid", new PropertyValue.Text("coarse")),
            .. settings.Select(s => new SceneEdit.SetProperty(id, TraitKeys.Plasma, s.Key, s.Value))])).Scene with { TimeScale = 10 };
        return (scene, (SceneObject)scene.Nodes[id]);
    }

    private PlasmaWorld World(Scene scene) => new(scene, devices.AcceleratorFor(DeviceRole.Physics));

    /// <summary>始まる前の姿は、時刻0の計算の状態と同じ。</summary>
    [Theory]
    [InlineData("vortex")]
    [InlineData("shear")]
    [InlineData("blast")]
    public void Still_picture_is_the_state_at_time_zero(string start)
    {
        var (scene, node) = Sheet(("start", new PropertyValue.Text(start)));
        using var world = World(scene);
        var (still, begun) = (PlasmaWorld.Still(node, scene.WorldPose(node.Id)).Plasma!, world.Look().Surfaces[node.Id].Plasma!);
        for (var i = 0; i < still.Cells.Length; i++)
        {
            Assert.Equal(still.Cells[i].Density, begun.Cells[i].Density, 1e-5f);
            Assert.InRange(begun.Cells[i].Temperature / still.Cells[i].Temperature, 0.9999, 1.0001);
            Assert.Equal(still.Cells[i].Field, begun.Cells[i].Field, 1e-3f);
        }
        for (var i = 0; i < still.Flux.Length - 1; i++)
            Assert.Equal(still.Flux[i] - still.Flux[0], begun.Flux[i], 1e-4f);
    }

    /// <summary>始めの温度、磁場、エネルギーが、SI 単位で入れた値のとおりになる。動かしても合計は変わらない。</summary>
    [Fact]
    public void Quantities_are_in_SI_units_and_totals_are_kept()
    {
        const double proton = 1.67262192e-27, boltzmann = 1.380649e-23, size = 1e7, number = 1e15, speed = 1.66e5, field = 1.45e-4;
        var (scene, node) = Sheet();
        using var world = World(scene);
        var start = world.Look();
        var volume = size * size * size;
        Assert.Equal(1, start.Total.KineticEnergy / (number * proton * speed * speed / 2 * volume), 1e-3);
        Assert.Equal(1, start.Total.Heat / (3 * number * boltzmann * 1e6 * volume), 1e-3);
        // 磁場の2乗の平均は、横の成分が field² ÷ 2、縦の成分も同じ。
        Assert.Equal(1, start.Total.PotentialEnergy / (field * field / (2 * Electromagnetism.Permeability) * volume), 2e-2);
        Assert.Equal(1e6, start.Total.Temperature!.Value, 1e2);
        Assert.Equal(1, start.Bodies[node.Id].Mass / (number * proton * volume), 1e-3);
        Assert.InRange(start.Bodies[node.Id].Plasma!.Value.Speed, 0.99 * Math.Sqrt(2) * speed, Math.Sqrt(2) * speed);
        for (var i = 0; i < 100; i++)
            world.Step();
        var end = world.Look();
        Assert.Null(world.Halt);
        Assert.True(end.Total.PotentialEnergy > 1.02 * start.Total.PotentialEnergy, "流れが磁力線を引き伸ばし、磁場のエネルギーが増える");
        Assert.InRange(end.Total.EnergyError, -1e-6, 1e-6);
        Assert.InRange(end.Total.MassError, -1e-6, 1e-6);
        Assert.InRange(end.Total.MomentumError, 0, 1e-6);
    }

    /// <summary>爆発は、磁力線に沿う向きへ長く伸びる。磁場が無ければ丸く広がる。</summary>
    [Theory]
    [InlineData(1e-3, 1.5, 10)]
    [InlineData(0, 0.95, 1.05)]
    public void Explosion_stretches_along_the_field(double field, double least, double most)
    {
        var (scene, node) = Sheet(("start", new PropertyValue.Text("blast")), ("field", new PropertyValue.Real(field)));
        using var world = World(scene);
        for (var t = 0.0; t < 5; t += world.TimeStep)
            world.Step();
        var sheet = world.Look().Surfaces[node.Id].Plasma!;
        double along = 0, across = 0;
        for (var i = 0; i < sheet.Cells.Length; i++)
        {
            var (x, y, hot) = (i % sheet.Side - (sheet.Side - 1) / 2.0, i / sheet.Side - (sheet.Side - 1) / 2.0, sheet.Cells[i].Density < 0.5f ? 1 : 0);
            // 熱い気体が押し広げた、密度の低い所の形。まわりへ伝わる波は数えない。
            (along, across) = (along + hot * (x + y) * (x + y), across + hot * (x - y) * (x - y));
        }
        Assert.InRange(Math.Sqrt(along / across), least, most);
    }

    [Fact]
    public void Speeds_near_light_and_other_physics_are_refused()
    {
        Assert.Contains("光速", Assert.Throws<WorldException>(() => World(Sheet(("field", new PropertyValue.Real(1))).Scene)).Error.Message.Ja);
        var (scene, _) = Sheet();
        var crowded = SceneEditor.Apply(scene, new SceneEdit.AddObject(Guid.NewGuid(), "もう1つ", null, [TraitKeys.Plasma])).Scene;
        Assert.Throws<WorldException>(() => World(crowded));
    }
}
