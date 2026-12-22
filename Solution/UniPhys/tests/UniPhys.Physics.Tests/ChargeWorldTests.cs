using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Tests;

/// <summary>シーンに置いた荷電粒子。</summary>
public sealed class ChargeWorldTests
{
    private Scene scene = Scene.Create(SceneScale.Normal);

    private void Edit(params SceneEdit[] edits) => scene = SceneEditor.Apply(scene, new SceneEdit.Batch([.. edits])).Scene;

    private Guid Add(string kind, Vector3D position, params (string Trait, string Key, PropertyValue Value)[] values)
    {
        var id = Guid.NewGuid();
        Edit([new SceneEdit.AddObject(id, kind + scene.Nodes.Count, null, [TraitKeys.Shape, TraitKeys.Electromagnetism]), new SceneEdit.SetPose(id, new(position, QuaternionD.Identity)),
            new SceneEdit.SetProperty(id, TraitKeys.Electromagnetism, "role", new PropertyValue.Text(kind)), .. values.Select(v => new SceneEdit.SetProperty(id, v.Trait, v.Key, v.Value))]);
        return id;
    }

    private Guid Particle(string particle, Vector3D position, Vector3D velocity) => Add("particle", position,
        (TraitKeys.Electromagnetism, "particle", new PropertyValue.Text(particle)), (TraitKeys.Electromagnetism, "velocity", new PropertyValue.Vector(velocity)));

    private void Coil(double z) => Add("coil", new(0, 0, z), (TraitKeys.Shape, "kind", new PropertyValue.Text("torus")), (TraitKeys.Shape, "minorRadius", new PropertyValue.Real(0.006)), (TraitKeys.Shape, "majorRadius", new PropertyValue.Real(0.1)),
        (TraitKeys.Electromagnetism, "turns", new PropertyValue.Real(100)), (TraitKeys.Electromagnetism, "voltage", new PropertyValue.Real(1)));

    /// <summary>向かい合わせのコイルの間で、電子は中心のまわりを回り、1周すると元の所に戻る。陽電子は逆に回る。</summary>
    [Theory]
    [InlineData("electron", 1)]
    [InlineData("positron", -1)]
    public void Electron_circles_between_two_coils(string particle, int turn)
    {
        const double radius = 0.02;
        Coil(-0.05);
        Coil(0.05);
        var field = Math.Pow(0.8, 1.5) * Electromagnetism.Permeability * 100 / (1e4 * 1.68e-8 * 0.2 / 3.6e-5) / 0.1;
        var spin = 1.602176634e-19 * field / 9.1093837139e-31;
        var id = Particle(particle, new(radius, 0, 0), new(0, turn * spin * radius, 0));
        using var world = new ChargeWorld(scene, _ => null);
        var steps = (int)Math.Round(2 * Math.PI / spin / world.TimeStep);
        for (var i = 1; i <= steps; i++)
        {
            world.Step();
            Assert.InRange(world.Look().Poses[id].Position.Length / radius, 0.99, 1.01);
            if (i == steps / 4)
                Assert.InRange(turn * world.Look().Poses[id].Position.Y / radius, 0.98, 1.01);
        }
        var end = world.Look();
        Assert.InRange((end.Poses[id].Position - new Vector3D(radius, 0, 0)).Length / radius, 0, 0.05);
        Assert.InRange(end.Total.EnergyError, -1e-9, 1e-9);
        Assert.InRange(end.Bodies[id].Magnetic!.Value / field, 0.99, 1.01);
    }

    /// <summary>止めておいた2つの電子は、電気の力で離れ、位置エネルギーが運動エネルギーに変わる。</summary>
    [Fact]
    public void Two_electrons_push_each_other_apart()
    {
        var (a, b) = (Particle("electron", new(-5e-4, 0, 0), Vector3D.Zero), Particle("electron", new(5e-4, 0, 0), Vector3D.Zero));
        using var world = new ChargeWorld(scene, _ => null);
        var before = world.Look().Total.PotentialEnergy;
        while (world.Look().Poses[b].Position.X < 2e-3)
            world.Step();
        var end = world.Look();
        Assert.Equal(0.25, end.Total.PotentialEnergy / before, 1e-2);
        Assert.InRange(end.Total.EnergyError, -1e-3, 1e-3);
        Assert.InRange((end.Bodies[a].Velocity + end.Bodies[b].Velocity).Length / end.Bodies[b].Velocity.Length, 0, 1e-9);
    }

    /// <summary>物体に当たった粒子は止まり、エネルギーが熱になる。</summary>
    [Fact]
    public void Particle_stops_in_a_wall_and_leaves_its_energy_as_heat()
    {
        var id = Particle("proton", Vector3D.Zero, new(1e6, 0, 0));
        var wall = Guid.NewGuid();
        Edit(new SceneEdit.AddObject(wall, "wall", null, [TraitKeys.Shape]), new SceneEdit.SetPose(wall, new(new(0.15, 0, 0), QuaternionD.Identity)),
            new SceneEdit.SetProperty(wall, TraitKeys.Shape, "kind", new PropertyValue.Text("box")), new SceneEdit.SetProperty(wall, TraitKeys.Shape, "size", new PropertyValue.Vector(Vector3D.One * 0.1)));
        using var world = new ChargeWorld(scene, _ => null);
        var energy = world.Look().Total.KineticEnergy;
        for (var i = 0; i * world.TimeStep < 3e-7; i++)
            world.Step();
        var end = world.Look();
        Assert.InRange(end.Poses[id].Position.X, 0.1, 0.102);
        Assert.Equal(1, end.Total.Heat / energy, 1e-9);
        Assert.Equal(Vector3D.Zero, end.Bodies[id].Velocity);
    }

    /// <summary>場の断面の色の濃さに、最も濃い色の強さを掛けると、その点の磁場に戻る。磁石の軸の上では、円柱の磁石の式に合う。</summary>
    [Fact]
    public void Section_shows_the_field_of_a_magnet()
    {
        Add("magnet", Vector3D.Zero, (TraitKeys.Shape, "kind", new PropertyValue.Text("cylinder")), (TraitKeys.Shape, "radius", new PropertyValue.Real(0.01)), (TraitKeys.Shape, "height", new PropertyValue.Real(0.02)));
        Particle("electron", new(0, 0, 0.1), Vector3D.Zero);
        var section = Guid.NewGuid();
        // 面の Z は磁石の軸と同じ。面の真ん中は、磁石の端から 2 cm。
        Edit(new SceneEdit.AddObject(section, "section", null, [TraitKeys.FieldSlice]), new SceneEdit.SetPose(section, new(new(0, 0, 0.03), QuaternionD.Identity)),
            new SceneEdit.SetProperty(section, TraitKeys.FieldSlice, "component", new PropertyValue.Text("z")), new SceneEdit.SetProperty(section, TraitKeys.FieldSlice, "fullMagnetic", new PropertyValue.Real(0.1)),
            new SceneEdit.SetProperty(section, TraitKeys.FieldSlice, "width", new PropertyValue.Real(0.001)), new SceneEdit.SetProperty(section, TraitKeys.FieldSlice, "height", new PropertyValue.Real(0.001)));
        using var world = new ChargeWorld(scene, _ => null);
        var slice = world.Look().Surfaces[section].Slice!;
        var exact = 1.2 / 2 * (0.04 / Math.Sqrt(0.04 * 0.04 + 1e-4) - 0.02 / Math.Sqrt(0.02 * 0.02 + 1e-4));
        Assert.Equal(1, slice.Values[slice.Y / 2 * slice.X + slice.X / 2] * slice.Full / exact, 1e-3);
        Assert.True(slice.Signed);
        // 矢印は、軸に近い所ではほとんど面に垂直なので短く、軸から離れる向きに傾く。
        var arrows = slice.Arrows!;
        var last = arrows.Items[arrows.Y / 2 * arrows.X + arrows.X - 1];
        Assert.InRange(last.X, 0.005, 0.1);
        Assert.Equal(1 + Math.Log10(exact / 0.1) / 3, last.Opacity, 1e-3);
    }

    [Fact]
    public void Speed_of_light_is_refused()
    {
        Particle("electron", Vector3D.Zero, new(3e8, 0, 0));
        Assert.Contains("光速", Assert.Throws<WorldException>(() => new ChargeWorld(scene, _ => null)).Error.Message.Ja);
    }
}
