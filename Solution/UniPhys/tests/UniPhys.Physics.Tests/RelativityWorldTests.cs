using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>光速に近い速さで動く物体のシーン（M6 の L-4）。</summary>
public sealed class RelativityWorldTests
{
    private const double light = 299_792_458;
    private Scene scene = Scene.Create(SceneScale.Normal);

    private Guid Add(string name, Vector3D position, Vector3D velocity, string kind = "box", Vector3D? spin = null, string model = "auto")
    {
        var id = Guid.NewGuid();
        scene = SceneEditor.Apply(scene, new SceneEdit.Batch([new SceneEdit.AddObject(id, name, null, [TraitKeys.Shape, TraitKeys.Dynamics]), new SceneEdit.SetPose(id, new(position, QuaternionD.Identity)),
            new SceneEdit.SetProperty(id, TraitKeys.Shape, "kind", new PropertyValue.Text(kind)), new SceneEdit.SetProperty(id, TraitKeys.Dynamics, "density", new PropertyValue.Real(1000)), new SceneEdit.SetProperty(id, TraitKeys.Dynamics, "model", new PropertyValue.Text(model)),
            new SceneEdit.SetProperty(id, TraitKeys.Dynamics, "velocity", new PropertyValue.Vector(velocity)), new SceneEdit.SetProperty(id, TraitKeys.Dynamics, "angularVelocity", new PropertyValue.Vector(spin ?? Vector3D.Zero))])).Scene;
        return id;
    }

    /// <summary>L-4: 光速の 0.994 倍のミュー粒子が大気を 15 km 進む間に、一緒に動く時計は約 5.5 µs しか進まない。</summary>
    [Fact]
    public void Muon_clock_runs_slow()
    {
        var id = Add("ミュー粒子", Vector3D.Zero, new(0, 0, -0.994 * light));
        Assert.True(RelativityWorld.Fits(scene));
        using var world = new RelativityWorld(scene, _ => null);
        while (world.Look().Poses[id].Position.Z > -15000)
            world.Step();
        var body = world.Look().Bodies[id];
        var time = -world.Look().Poses[id].Position.Z / (0.994 * light);
        Assert.Equal(1, body.Clock!.Value.Time / (time * Math.Sqrt(1 - 0.994 * 0.994)), 1e-9);
        Assert.InRange(body.Clock!.Value.Time, 5.4e-6, 5.6e-6);
        // 1 m³ の水の運動エネルギー (γ − 1)mc²。
        Assert.Equal(1, body.KineticEnergy / ((1 / Math.Sqrt(1 - 0.994 * 0.994) - 1) * 1000 * light * light), 1e-9);
    }

    /// <summary>遅い物体では、運動エネルギーがニュートン力学の値になる。回転も時計の遅れに従う。</summary>
    [Fact]
    public void Slow_companion_follows_newton()
    {
        var fast = Add("速い", new(0, 10, 0), new(0.6 * light, 0, 0), spin: new(0, 0, 1e5));
        var slow = Add("遅い", Vector3D.Zero, new(30, 0, 0));
        using var world = new RelativityWorld(scene, _ => null);
        for (var i = 0; i < 100; i++)
            world.Step();
        var view = world.Look();
        Assert.Equal(1, view.Bodies[slow].KineticEnergy / (0.5 * 1000 * 900), 1e-9);
        Assert.Equal(0.8, view.Bodies[fast].Clock!.Value.Time / view.Bodies[slow].Clock!.Value.Time, 1e-9);
        Assert.Equal(1e5 * view.Bodies[fast].Clock!.Value.Time, 2 * Math.Asin(view.Poses[fast].Rotation.Z), 1e-9);
    }

    /// <summary>長さ 1 m の箱は、光速の 0.8 倍で 0.6 m に縮むので、縮まない時より遅くぶつかる。</summary>
    [Fact]
    public void Contracted_body_hits_later()
    {
        var id = Add("箱", Vector3D.Zero, new(0.8 * light, 0, 0));
        Add("壁", new(5, 0, 0), Vector3D.Zero, model: "fixed");
        using var world = new RelativityWorld(scene, _ => null);
        while (world.Halt is null)
            world.Step();
        // 壁の面は 4.5 m。箱の先は、中心から 0.3 m。
        Assert.InRange(world.Look().Poses[id].Position.X, 4.2, 4.2 + 1.01 * 0.8 * light * world.TimeStep);
        Assert.Contains("ぶつかりました", world.Halt!.Value.Ja);
    }

    [Fact]
    public void Speed_of_light_and_fast_spin_are_refused()
    {
        Add("速すぎる", Vector3D.Zero, new(light, 0, 0));
        Assert.Contains("光速", Assert.Throws<WorldException>(() => new RelativityWorld(scene, _ => null)).Error.Message.Ja);
        scene = Scene.Create(SceneScale.Normal);
        Add("回りすぎ", Vector3D.Zero, new(0.5 * light, 0, 0), spin: new(0, 0, 1e8));
        Assert.Contains("回転", Assert.Throws<WorldException>(() => new RelativityWorld(scene, _ => null)).Error.Message.Ja);
    }

    [Fact]
    public void Magnets_are_refused_instead_of_ignored()
    {
        Add("箱", Vector3D.Zero, new(0.5 * light, 0, 0));
        scene = SceneEditor.Apply(scene, new SceneEdit.AddObject(Guid.NewGuid(), "磁石", null, [TraitKeys.Shape, TraitKeys.Dynamics, TraitKeys.Electromagnetism])).Scene;
        Assert.Contains("電磁気", Assert.Throws<WorldException>(() => new RelativityWorld(scene, _ => null)).Error.Message.Ja);
    }
}
