using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Fields;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>星団と銀河のシーン。</summary>
public sealed class StarWorldTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private ILGPU.Runtime.Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    private static Scene Add(Scene scene, string kind, double count, double x = 0, double velocity = 0)
    {
        // 並びが毎回同じになるよう、番号を固定する。
        var id = new Guid(scene.Nodes.Count + 1, 0, 0, new byte[8]);
        SceneEdit Set(string key, PropertyValue value) => new SceneEdit.SetProperty(id, TraitKeys.Stars, key, value);
        return SceneEditor.Apply(scene, new SceneEdit.Batch([new SceneEdit.AddObject(id, "星", null, [TraitKeys.Stars]), new SceneEdit.SetPose(id, new(new(x * StarField.LightYear, 0, 0), QuaternionD.Identity)),
            Set("kind", new PropertyValue.Text(kind)), Set("count", new PropertyValue.Real(count)), Set("velocity", new PropertyValue.Vector(new(velocity, 0, 0)))])).Scene;
    }

    /// <summary>星団も円盤も、放っておけば大きさを保つ。</summary>
    [Theory]
    [InlineData("cluster", 0.05)]
    [InlineData("disk", 0.12)]
    public void Lone_group_keeps_its_size(string kind, double tolerance)
    {
        using var world = new StarWorld(Add(Scene.Create(SceneScale.Macro), kind, 1500), Accelerator);
        var body = Assert.Single(world.Look().Bodies.Values);
        var radius = 10 * StarField.LightYear;
        Assert.Equal(1, body.Stars!.HalfRadius / radius, 0.02);
        Assert.Equal(1e5, body.Mass / StarField.Sun, 1);
        // 半径の所を1周する時間の、約3倍。
        var time = 3 * 2 * Math.PI * Math.Sqrt(radius * radius * radius / (StarField.Gravity * body.Mass / 2));
        for (var i = 0; i < time / world.TimeStep; i++)
            world.Step();
        var look = world.Look();
        Assert.Equal(1, look.Bodies.Values.First().Stars!.HalfRadius / radius, tolerance);
        Assert.InRange(Math.Abs(look.Total.EnergyError), 0, 2e-3);
        Assert.InRange(look.Total.MomentumError, 0, 1e-4);
        Assert.InRange(look.Total.AngularMomentumError, 0, 1e-3);
        Assert.Null(world.Halt);
    }

    [Fact]
    public void Two_clusters_fall_together_and_keep_the_energy()
    {
        var scene = Add(Add(Scene.Create(SceneScale.Macro), "cluster", 500, 20), "cluster", 500, -20);
        using var world = new StarWorld(scene, Accelerator);
        double Gap() => world.Look().Poses.Values.ToArray() is var p ? (p[0].Position - p[1].Position).Length / StarField.LightYear : 0;
        Assert.Equal(40, Gap(), 0.01);
        // 2つの点が、止まった所から落ちてぶつかるまでの時間。
        var time = Math.PI * Math.Sqrt(Math.Pow(40 * StarField.LightYear, 3) / (8 * StarField.Gravity * 2e5 * StarField.Sun));
        var nearest = 40.0;
        for (var i = 0; i < 1.3 * time / world.TimeStep; i++)
        {
            world.Step();
            if (i % 50 == 0)
                nearest = Math.Min(nearest, Gap());
        }
        Assert.InRange(nearest, 0, 4);
        Assert.InRange(Math.Abs(world.Look().Total.EnergyError), 0, 3e-3);
        Assert.InRange(world.Look().Total.MomentumError, 0, 1e-4);
    }

    /// <summary>幅の広い命令を使う CPU 用の計算と、GPU と同じ計算の結果が合う。</summary>
    [Fact]
    public void Both_ways_to_add_up_the_forces_agree()
    {
        var stars = StarScenarios.Plummer(333);
        using var a = new StarSolver(Accelerator, stars, softening: 0.05);
        using var b = new StarSolver(Accelerator, stars, softening: 0.05, wide: false);
        a.Step(0.01, 20);
        b.Step(0.01, 20);
        Assert.InRange(a.Read().Zip(b.Read(), (p, q) => (p.Position - q.Position).Length).Max(), 0, 1e-5);
        Assert.Equal(b.Totals().Potential, a.Totals().Potential, 5);
    }

    [Fact]
    public void Preview_shows_the_stars_where_the_computation_starts()
    {
        var scene = Add(Scene.Create(SceneScale.Macro), "disk", 200, 5);
        using var world = new StarWorld(scene, Accelerator);
        var (before, after) = (StarField.Preview(scene)!.Values.Single(), world.Look().Surfaces.Values.Single());
        Assert.Equal(200, before.Vertices.Length);
        Assert.InRange(before.Vertices.Zip(after.Vertices, (p, q) => (p - q).Length).Max() / StarField.LightYear, 0, 1e-4);
        Assert.Null(StarField.Preview(Scene.Create(SceneScale.Macro)));
    }

    [Fact]
    public void Moving_bodies_and_too_many_points_are_refused()
    {
        var scene = Add(Scene.Create(SceneScale.Macro), "cluster", 100);
        Assert.Throws<WorldException>(() => new StarWorld(Add(scene, "disk", 150_000), Accelerator));
        var body = SceneEditor.Apply(scene, new SceneEdit.AddObject(Guid.NewGuid(), "球", null, [TraitKeys.Shape, TraitKeys.Dynamics])).Scene;
        Assert.Throws<WorldException>(() => new StarWorld(body, Accelerator));
    }

    [Fact]
    public void Camera_moves_to_show_the_whole_object()
    {
        var scene = Add(Scene.Create(SceneScale.Macro), "cluster", 100, 7);
        var camera = FreeCameraControl.Fit(scene.View.FreeCamera, scene, scene.Nodes.Keys.Single());
        Assert.Equal(7, camera.Target.X / StarField.LightYear, 6);
        Assert.InRange(camera.Distance / StarField.LightYear, 40, 120);
        Assert.InRange(FreeCameraControl.Zoom(camera, 1, SceneScale.Macro).Distance / camera.Distance, 0.89, 0.91);
    }
}
