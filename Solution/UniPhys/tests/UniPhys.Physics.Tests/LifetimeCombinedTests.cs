using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>「時間」の特性で現れたり消えたりする物と、ほかの物理の組み合わせ。理論値と比べる。</summary>
public sealed partial class SceneRuleTests
{
    private const double G = 9.81;

    private static SceneEdit[] Timed(Guid id, double appear, double? disappear = null) =>
    [
        new SceneEdit.AddTrait(id, TraitKeys.Lifetime), Set(id, TraitKeys.Lifetime, "appear", Real(appear)),
        .. disappear is { } end ? new SceneEdit[] { Set(id, TraitKeys.Lifetime, "end", Text("at")), Set(id, TraitKeys.Lifetime, "disappear", Real(end)) } : [],
    ];

    private static Scene Weightless(Scene scene) => scene with { Gravity = Vector3D.Zero };

    [Fact]
    public void 後から現れる弾性体は現れた時から初速度で飛び回る()
    {
        var scene = Weightless(Build(
            [.. Solid(Box, "ゴム", "sphere", new(0, -3, 1), 0.2, "elastic"), .. Timed(Box, 0.1),
             Set(Box, TraitKeys.Dynamics, "velocity", Vector(0, 0, 2))]));
        using var early = Run(scene, 0.05);
        Assert.False(early.Look().Bodies.ContainsKey(Box));
        using var world = Run(scene, 0.3);
        var view = world.Look();
        var at = 0.3 + world.TimeStep;
        Assert.Equal(1 + 2 * (at - 0.1), view.Poses[Box].Position.Z, 0.02);
        Assert.Equal(2, view.Bodies[Box].Velocity.Z, 0.01);
        Assert.InRange(view.Total.MomentumError, 0, 0.01);
    }

    [Theory]
    [InlineData("rigid", "elastic")]
    [InlineData("elastic", "rigid")]
    [InlineData("elastic", "elastic")]
    public void 消えた物は弾性体や剛体の行く手を塞がない(string wall, string ball)
    {
        var scene = Weightless(Build(
            [.. Solid(Box, "球", "sphere", new(0, -3, 1), 0.2, ball), Set(Box, TraitKeys.Dynamics, "velocity", Vector(2, 0, 0)),
             .. Solid(Other, "消える壁", "box", new(0.3, -3, 1), 0.2, wall), .. Timed(Other, 0, 0.02)]));
        using var world = Run(scene, 0.3);
        var view = world.Look();
        Assert.False(view.Bodies.ContainsKey(Other));
        var at = 0.3 + world.TimeStep;
        Assert.Equal(2 * at, view.Poses[Box].Position.X, 0.02);
        Assert.Equal(2, view.Bodies[Box].Velocity.X, 0.01);
    }

    [Fact]
    public void 消えた帯電物は力を及ぼさず現れてから引き合う()
    {
        var scene = Weightless(Build(
            [.. Solid(Box, "正", "sphere", new(0, -3, 1), 0.1, "rigid"), Set(Box, TraitKeys.Dynamics, "charge", Real(1e-6)),
             .. Solid(Other, "負", "sphere", new(0.5, -3, 1), 0.1, "rigid"), Set(Other, TraitKeys.Dynamics, "charge", Real(-1e-6)), .. Timed(Other, 0.2)]));
        using var early = Run(scene, 0.15);
        Assert.Equal(0, early.Look().Bodies[Box].Velocity.X, 1e-9);
        using var world = Run(scene, 0.3);
        var view = world.Look();
        var (a, b) = (view.Bodies[Box], view.Bodies[Other]);
        // 0.1 秒の間に受けた力積は F t。離れはほとんど変わらない。
        var expected = 8.9875517923e9 * 1e-12 / (0.5 * 0.5) * 0.1 / a.Mass;
        Assert.Equal(expected, a.Velocity.X, expected * 0.05);
        Assert.Equal(-a.Velocity.X * a.Mass, b.Velocity.X * b.Mass, expected * a.Mass * 1e-3);
    }

    [Fact]
    public void 消えた熱い物は熱を伝えず現れてから伝える()
    {
        SceneEdit[] Heated(Guid id, double temperature) => [new SceneEdit.AddTrait(id, TraitKeys.Heat), Set(id, TraitKeys.Heat, "temperature", Real(temperature)), Set(id, TraitKeys.Heat, "surroundings", Real(300)), Set(id, TraitKeys.Heat, "transfer", Real(0)), Set(id, TraitKeys.Heat, "emissivity", Real(0))];
        var scene = Weightless(Build(
            [.. Solid(Box, "冷", "box", new(0, -3, 1), 0.1, "rigid"), .. Heated(Box, 300),
             .. Solid(Other, "熱", "box", new(0.1, -3, 1), 0.1, "rigid"), .. Heated(Other, 500), .. Timed(Other, 1)]));
        using var early = Run(scene, 0.9);
        Assert.Equal(300, early.Look().Bodies[Box].Temperature!.Value.Mean, 1e-3);
        using var world = Run(scene, 3);
        Assert.True(world.Look().Bodies[Box].Temperature!.Value.Mean > 300.5);
        // 2つの熱の和は変わらない。
        var view = world.Look();
        Assert.Equal(800, view.Bodies[Box].Temperature!.Value.Mean + view.Bodies[Other].Temperature!.Value.Mean, 0.05);
    }

    [Fact]
    public void 関節でつないだ相手が消えると自由落下する()
    {
        var joint = Guid.NewGuid();
        var scene = Build(
            [.. Solid(Other, "吊り元", "sphere", new(0, -3, 3), 0.2, "fixed"), .. Timed(Other, 0, 0.5),
             .. Solid(Box, "重り", "sphere", new(0, -3, 2), 0.2, "rigid"),
             new SceneEdit.AddObject(joint, "ひも", null, [TraitKeys.Joint]), new SceneEdit.SetPose(joint, new(new(0, -3, 3), QuaternionD.Identity)),
             Set(joint, TraitKeys.Joint, "first", new PropertyValue.Reference(Other)), Set(joint, TraitKeys.Joint, "second", new PropertyValue.Reference(Box))]);
        using var early = Run(scene, 0.45);
        Assert.Equal(2, early.Look().Poses[Box].Position.Z, 1e-3);
        using var world = Run(scene, 0.9);
        var view = world.Look();
        var fallen = 0.9 + world.TimeStep - 0.5;
        Assert.Equal(-G * fallen, view.Bodies[Box].Velocity.Z, G * 0.02);
        Assert.Equal(2 - G * fallen * fallen / 2, view.Poses[Box].Position.Z, 0.03);
    }

    [Fact]
    public void 動く相手より後に現れる関節の物は理由を示して断る()
    {
        var joint = Guid.NewGuid();
        var scene = Build(
            [.. Solid(Other, "先", "sphere", new(0, -3, 3), 0.2, "rigid"), .. Solid(Box, "後", "sphere", new(0, -3, 2), 0.2, "rigid"), .. Timed(Box, 0.5),
             new SceneEdit.AddObject(joint, "棒", null, [TraitKeys.Joint]), new SceneEdit.SetPose(joint, new(new(0, -3, 2.5), QuaternionD.Identity)),
             Set(joint, TraitKeys.Joint, "first", new PropertyValue.Reference(Other)), Set(joint, TraitKeys.Joint, "second", new PropertyValue.Reference(Box))]);
        var error = Assert.Throws<WorldException>(() => new SceneWorld(scene, Accelerator, _ => null));
        Assert.Contains("後に現れます", error.Error.Message.Ja);
    }

    [Fact]
    public void たくさんの世界でも時刻のとおりに現れて初速度で飛び消える()
    {
        var scene = Weightless(Build(
            [.. Solid(Box, "球", "sphere", new(0, -3, 1), 0.2, "rigid"), .. Timed(Box, 0.2, 0.6),
             Set(Box, TraitKeys.Dynamics, "velocity", Vector(0, 0, 2)), Set(Box, TraitKeys.Dynamics, "angularVelocity", Vector(1, 0, 0))]));
        using var batch = new SceneBatch(scene, Accelerator, _ => null, 2);
        var index = batch.Bodies.ToList().FindIndex(b => b.Id == Box);
        var now = 0.0;
        void Until(double time)
        {
            for (; now < time; now += batch.TimeStep)
                batch.Step();
        }
        Pose At() => batch.Poses(1).Single(p => p.Id == Box).Pose;
        Until(0.1);
        Assert.True(At().Position.Z < -1000);
        Until(0.5);
        Assert.Equal(1 + 2 * (now - 0.2), At().Position.Z, 0.02);
        Until(0.7);
        Assert.True(At().Position.Z < -1000);
    }

    [Fact]
    public void 仕切りが消えると水が流れ出し水の量は変わらない()
    {
        SceneEdit[] Wall(string name, Guid id, Vector3D at, Vector3D size) =>
            [.. Solid(id, name, "box", at, 0.1, "fixed"), Set(id, TraitKeys.Shape, "size", Vector(size.X, size.Y, size.Z))];
        var gate = Guid.NewGuid();
        var scene = Build(
            [.. Wall("左", Guid.NewGuid(), new(-0.35, -3, 0.2), new(0.1, 0.4, 0.4)), .. Wall("右", Guid.NewGuid(), new(0.35, -3, 0.2), new(0.1, 0.4, 0.4)),
             .. Wall("手前", Guid.NewGuid(), new(0, -3.2, 0.2), new(0.8, 0.1, 0.4)), .. Wall("奥", Guid.NewGuid(), new(0, -2.8, 0.2), new(0.8, 0.1, 0.4)),
             .. Wall("仕切り", gate, new(0, -3, 0.2), new(0.1, 0.3, 0.4)), .. Timed(gate, 0, 0.3),
             .. Solid(Other, "水", "box", new(-0.175, -3, 0.12), 0.3, "fluid"), Set(Other, TraitKeys.Shape, "size", Vector(0.25, 0.3, 0.24))]);
        using var early = Run(scene, 0.25);
        var before = early.Look().Bodies[Other];
        Assert.InRange(early.Look().Surfaces[Other].Vertices.Max(v => v.X), -1, 0.05);
        using var world = Run(scene, 1.0);
        var after = world.Look();
        Assert.False(after.Bodies.ContainsKey(gate));
        Assert.True(after.Surfaces[Other].Vertices.Max(v => v.X) > 0.15);
        Assert.Equal(before.Mass, after.Bodies[Other].Mass, before.Mass * 0.02);
    }
}
