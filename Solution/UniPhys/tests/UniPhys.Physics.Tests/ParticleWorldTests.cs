using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Micro;

namespace UniPhys.Physics.Tests;

/// <summary>シーンの粒子集団と容器。</summary>
public sealed class ParticleWorldTests : IDisposable
{
    private const double nm = 1e-9;
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Scene scene = Scene.Create(SceneScale.Micro);

    public void Dispose() => devices.Dispose();

    private Guid Add(string[] traits, Vector3D position = default, params (string Trait, string Key, PropertyValue Value)[] values)
    {
        var id = Guid.NewGuid();
        scene = SceneEditor.Apply(scene, new SceneEdit.Batch([new SceneEdit.AddObject(id, $"物体{scene.Nodes.Count}", null, [.. traits]), new SceneEdit.SetPose(id, new(position, QuaternionD.Identity)),
            .. values.Select(v => new SceneEdit.SetProperty(id, v.Trait, v.Key, v.Value))])).Scene;
        return id;
    }

    private Guid Ball(double radius, Vector3D position = default, params (string, string, PropertyValue)[] values) =>
        Add([TraitKeys.Shape, TraitKeys.Particles], position, [("shape", "radius", Real(radius)), .. values]);

    private Guid Box(double side) => Add([TraitKeys.Container], default, ("container", "size", new PropertyValue.Vector(Vector3D.One * side)));

    private static PropertyValue Real(double value) => new PropertyValue.Real(value);
    private IWorld World() => MicroWorld.Create(scene, devices.AcceleratorFor(DeviceRole.Physics), _ => null);

    /// <summary>熱い結晶の玉が、容器の中で気体になる。壁との力積も数えた保存則が保たれ、温度と圧力は理想気体の式にほぼ従う。</summary>
    [Fact]
    public void Hot_crystal_becomes_a_gas_that_pushes_the_walls()
    {
        Box(12 * nm);
        var ball = Ball(1.2 * nm, new(1 * nm, 0, 0), ("particles", "temperature", Real(900)));
        using var world = World();
        var before = world.Look();
        Assert.InRange(before.Total.Temperature!.Value, 780, 1020);
        for (var i = 0; i < 6000; i++)
            world.Step();
        var after = world.Look();
        Assert.Null(world.Halt);
        Assert.InRange(after.Total.EnergyError, -1e-3, 1e-3);
        Assert.InRange(after.Total.MomentumError, 0, 1e-3);
        Assert.InRange(after.Total.AngularMomentumError, 0, 1e-3);
        var ideal = after.Total.Particles * Substance.Boltzmann * after.Total.Temperature!.Value / Math.Pow(12 * nm, 3);
        Assert.InRange(after.Total.Pressure!.Value / ideal, 0.6, 1.4);
        var cloud = after.Surfaces[ball];
        Assert.Equal(after.Total.Particles, cloud.Vertices.Length);
        Assert.All(cloud.Vertices, v => Assert.True(Math.Max(Math.Abs(v.X), Math.Max(Math.Abs(v.Y), Math.Abs(v.Z))) <= 6.001 * nm));
    }

    /// <summary>冷たい固体は形を保ち、初めに配った熱のエネルギーのとおり、温度は初めの値の近くに留まる。</summary>
    [Theory]
    [InlineData("argon", 30)]
    [InlineData("salt", 300)]
    public void Cold_crystal_keeps_its_shape_and_temperature(string substance, double temperature)
    {
        // 塩は、結晶の周期に合わせた立方体にする。球に切ると表面の電荷がつり合わず、並びが崩れる。
        var ball = Ball(1.3 * nm, default, ("shape", "kind", new PropertyValue.Text(substance == "salt" ? "box" : "sphere")), ("shape", "size", new PropertyValue.Vector(Vector3D.One * (4 * 0.572 * nm))), ("particles", "substance", new PropertyValue.Text(substance)), ("particles", "temperature", Real(temperature)));
        using var world = World();
        double Reach() => Math.Sqrt(world.Look().Surfaces[ball].Vertices.Average(v => v.Length * v.Length));
        var reach = Reach();
        for (var i = 0; i < 1500; i++)
            world.Step();
        var after = world.Look();
        Assert.InRange(Reach() / reach, 0.95, 1.05);
        // 表面の粒子は結び付きが弱く、並びが少し変わる分だけ温度も動く。
        Assert.InRange(after.Total.Temperature!.Value / temperature, 0.7, 1.4);
        Assert.InRange(after.Total.EnergyError, -5e-3, 5e-3);
        Assert.Null(after.Total.Pressure);
    }

    /// <summary>投げた玉は、内側で振動しながら、重心がまっすぐ同じ速さで進む。</summary>
    [Fact]
    public void Thrown_crystal_moves_straight()
    {
        var ball = Ball(1 * nm, new(-2 * nm, 0, 0), ("particles", "velocity", new PropertyValue.Vector(new(200, 50, 0))));
        using var world = World();
        Assert.Equal(-2 * nm, world.Look().Poses[ball].Position.X, 1e-14);
        const int steps = 500;
        for (var i = 0; i < steps; i++)
            world.Step();
        var time = steps * world.TimeStep;
        var end = world.Look();
        Assert.Equal(200 * time - 2 * nm, end.Poses[ball].Position.X, 1e-13);
        Assert.Equal(50 * time, end.Poses[ball].Position.Y, 1e-13);
        Assert.Equal(200, end.Bodies[ball].Velocity.X, 0.1);
    }

    [Fact]
    public void Impossible_arrangements_are_explained()
    {
        Assert.Contains("動かすもの", Reason());
        Box(3 * nm);
        var ball = Ball(1 * nm);
        World().Dispose();
        Ball(1 * nm, new(0.5 * nm, 0, 0));
        Assert.Contains("近すぎる", Reason());
        scene = SceneEditor.Apply(scene, new SceneEdit.SetPose(ball, new(new(5 * nm, 0, 0), QuaternionD.Identity))).Scene;
        Assert.Contains("はみ出して", Reason());

        string Reason() => Assert.Throws<WorldException>(World).Error.Message.Ja;
    }
}
