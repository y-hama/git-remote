using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>条件で現れる・消える・動く物。</summary>
public sealed partial class SceneRuleTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    private static readonly Guid Floor = Guid.NewGuid(), Walker = Guid.NewGuid(), Lamp = Guid.NewGuid(), Box = Guid.NewGuid();

    private static PropertyValue Real(double v) => new PropertyValue.Real(v);
    private static PropertyValue Text(string v) => new PropertyValue.Text(v);
    private static PropertyValue Vector(double x, double y, double z) => new PropertyValue.Vector(new(x, y, z));

    private static Scene Build(params SceneEdit[] more)
    {
        SceneEdit.SetProperty Set(Guid id, string trait, string key, PropertyValue value) => new(id, trait, key, value);
        var scene = Scene.Create() with { Gravity = new(0, 0, -9.81) };
        SceneEdit[] edits =
        [
            new SceneEdit.AddObject(Floor, "床", null, [TraitKeys.Shape, TraitKeys.Dynamics]),
            Set(Floor, TraitKeys.Shape, "kind", Text("box")), Set(Floor, TraitKeys.Shape, "size", Vector(40, 40, 0.2)), Set(Floor, TraitKeys.Dynamics, "model", Text("fixed")),
            new SceneEdit.SetPose(Floor, new(new(0, 0, -0.1), QuaternionD.Identity)),
            // 摩擦の無い床を、+X へ 1 m/s で滑る。
            new SceneEdit.AddObject(Walker, "歩く箱", null, [TraitKeys.Shape, TraitKeys.Dynamics]),
            Set(Walker, TraitKeys.Shape, "kind", Text("box")), Set(Walker, TraitKeys.Shape, "size", Vector(0.4, 0.4, 0.4)),
            Set(Walker, TraitKeys.Dynamics, "friction", Real(0)), Set(Walker, TraitKeys.Dynamics, "velocity", Vector(1, 0, 0)),
            new SceneEdit.SetPose(Walker, new(new(0, 0, 0.2), QuaternionD.Identity)),
            .. more,
        ];
        foreach (var edit in edits)
            scene = SceneEditor.Apply(scene, edit).Scene;
        return scene;
    }

    private static SceneEdit[] LampFleeing() =>
    [
        new SceneEdit.AddObject(Lamp, "照明", null, [TraitKeys.Light, TraitKeys.Motion]),
        new SceneEdit.SetPose(Lamp, new(new(0, 2, 1.5), QuaternionD.Identity)),
        new SceneEdit.SetProperty(Lamp, TraitKeys.Motion, "target", new PropertyValue.Reference(Walker)),
        new SceneEdit.SetProperty(Lamp, TraitKeys.Motion, "gap", Real(2)),
    ];

    private static (double Distance, Vector3D Lamp, Vector3D Walker) Read(IEnumerable<(Guid Id, Pose Pose)> poses)
    {
        var at = poses.ToDictionary(p => p.Id, p => p.Pose.Position);
        var to = at[Lamp] - at[Walker];
        return (Math.Sqrt(to.X * to.X + to.Y * to.Y), at[Lamp], at[Walker]);
    }

    [Fact]
    public void 照明は距離を保ち相手の進む先へ滑らかに回る()
    {
        using var batch = new SceneBatch(Build(LampFleeing()), Accelerator, _ => null, 2);
        var before = Read(batch.Poses(1)).Lamp;
        var fastest = 0.0;
        for (var i = 0; i < 960; i++)
        {
            batch.Step();
            var now = Read(batch.Poses(1));
            Assert.InRange(now.Distance, 1.95, 2.05);
            fastest = Math.Max(fastest, (now.Lamp - before).Length / batch.TimeStep);
            before = now.Lamp;
        }
        var end = Read(batch.Poses(1));
        // 横にいた照明が、進む先（+X）へ回り込む。高さは変わらない。
        Assert.True(end.Lamp.X - end.Walker.X > 1.9, $"{end.Lamp} {end.Walker}");
        Assert.Equal(1.5, end.Lamp.Z, 1);
        // 跳ばない。相手の速さ 1 m/s と、回り込みの速さの範囲。
        Assert.True(fastest < 8, $"{fastest}");
    }

    [Fact]
    public void 画面の世界でも同じように動く()
    {
        using var world = new SceneWorld(Build(LampFleeing()), Accelerator, _ => null);
        for (var i = 0; i < 960; i++)
            world.Step();
        Assert.Null(world.Halt);
        var poses = world.Look().Poses;
        var to = poses[Lamp].Position - poses[Walker].Position;
        Assert.InRange(to.X, 1.9, 2.05);
    }

    [Fact]
    public void 相手が近づくと現れた物が落ち世界を戻すと消える()
    {
        var scene = Build(
            new SceneEdit.AddObject(Box, "出る箱", null, [TraitKeys.Shape, TraitKeys.Dynamics, TraitKeys.Presence]),
            new SceneEdit.SetProperty(Box, TraitKeys.Shape, "kind", Text("box")),
            new SceneEdit.SetProperty(Box, TraitKeys.Shape, "size", Vector(0.4, 0.4, 0.4)),
            new SceneEdit.SetPose(Box, new(new(4, 1, 2), QuaternionD.Identity)),
            new SceneEdit.SetProperty(Box, TraitKeys.Dynamics, "restitution", Real(0)),
            new SceneEdit.SetProperty(Box, TraitKeys.Presence, "when", Text("near")),
            new SceneEdit.SetProperty(Box, TraitKeys.Presence, "target", new PropertyValue.Reference(Walker)),
            new SceneEdit.SetProperty(Box, TraitKeys.Presence, "distance", Real(2)));
        using var batch = new SceneBatch(scene, Accelerator, _ => null, 1);
        double Height() => batch.Poses(0).First(p => p.Id == Box).Pose.Position.Z;
        batch.Step();
        Assert.True(Height() < -1000);
        // 歩く箱が水平の距離 2 m に入るのは、約 2.3 s。
        for (var i = 0; i < 480; i++)
            batch.Step();
        Assert.True(Height() < -1000);
        for (var i = 0; i < 480; i++)
            batch.Step();
        Assert.InRange(Height(), 0.15, 0.25);
        batch.Restart();
        Assert.True(Height() < -1000);
    }

    [Fact]
    public void 時刻を過ぎると固定した壁が現れて決めた位置へ動く()
    {
        var scene = Build(
            new SceneEdit.AddObject(Box, "壁", null, [TraitKeys.Shape, TraitKeys.Dynamics, TraitKeys.Presence, TraitKeys.Motion]),
            new SceneEdit.SetProperty(Box, TraitKeys.Shape, "kind", Text("box")),
            new SceneEdit.SetProperty(Box, TraitKeys.Shape, "size", Vector(0.2, 2, 1)),
            new SceneEdit.SetProperty(Box, TraitKeys.Dynamics, "model", Text("fixed")),
            new SceneEdit.SetPose(Box, new(new(5, 5, 0.5), QuaternionD.Identity)),
            new SceneEdit.SetProperty(Box, TraitKeys.Presence, "when", Text("after")),
            new SceneEdit.SetProperty(Box, TraitKeys.Presence, "time", Real(0.5)),
            new SceneEdit.SetProperty(Box, TraitKeys.Motion, "action", Text("point")),
            new SceneEdit.SetProperty(Box, TraitKeys.Motion, "when", Text("after")),
            new SceneEdit.SetProperty(Box, TraitKeys.Motion, "time", Real(1)),
            new SceneEdit.SetProperty(Box, TraitKeys.Motion, "point", Vector(5, 0, 0.5)),
            new SceneEdit.SetProperty(Box, TraitKeys.Motion, "speed", Real(2)));
        using var world = new SceneWorld(scene, Accelerator, _ => null);
        for (var i = 0; i < 120; i++)
            world.Step();
        Assert.False(world.Look().Bodies.ContainsKey(Box));
        for (var i = 0; i < 960; i++)
            world.Step();
        var at = world.Look().Poses[Box].Position;
        Assert.Equal(0, at.Y, 2);
        Assert.Equal(0.5, at.Z, 2);
    }

    [Fact]
    public void 相手を選んでいなければ知らせる()
    {
        var scene = Build(new SceneEdit.AddObject(Lamp, "照明", null, [TraitKeys.Light, TraitKeys.Motion]));
        var e = Assert.Throws<WorldException>(() => new SceneWorld(scene, Accelerator, _ => null));
        Assert.Contains("相手", e.Error.Message.Ja);
    }

    /// <summary>GPU で使うカーネルにできて、CPU の直接の呼び出しと同じ結果になる。</summary>
    [Fact]
    public void カーネルでも直接の呼び出しと同じになる()
    {
        ContinuumBody Sphere(Vector3D at, Vector3D velocity) => new(new(1000, 1e9, 0.3), _ => false, at - Vector3D.One, at + Vector3D.One, _ => velocity) { Exact = (SolidShape.Sphere(0.2), new(at, QuaternionD.Identity)) };
        BodyRule[] rules =
        [
            new(1, new(new(RuleWhen.Near, 0, default, 3, 0), false, true),
                new(new(RuleWhen.Always, 0, default, 0, 0), RuleAction.Keep, RuleSide.Ahead, 2, default, 0.5, 3, true), Ghost: true, Hold: true),
        ];
        double[] Run(bool kernel)
        {
            using var batch = new RigidBatch<double, Fp64>(Accelerator, 2, [Sphere(Vector3D.Zero, new(1, 0, 0)), Sphere(new(0, 2.5, 1), default)], rules: rules, kernel: kernel);
            batch.Settle();
            for (var i = 0; i < 120; i++)
                batch.Step(1.0 / 120);
            batch.Wait();
            var p = batch.Placement(1, 1);
            return [p.Position.X, p.Position.Y, p.Position.Z, p.Rotation.Z, p.Rotation.W];
        }
        var (a, b) = (Run(false), Run(true));
        for (var i = 0; i < a.Length; i++)
            Assert.Equal(a[i], b[i], 9);
        Assert.NotEqual(0, a[0]);
    }
}
