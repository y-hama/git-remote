using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Learning.Tests;

/// <summary>物に力を出させる行動（Push、Spin）。関節の無い物も動かせる。</summary>
public sealed class PushTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    private static LearningSetup Setup(string name)
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder!.FullName, "UniPhys.slnx")))
            folder = folder.Parent;
        return SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "learning", $"{name}.uniphys-learn.json"), out _).Learning!;
    }

    /// <summary>重力を無くしたシーンの、行動を決めたコード。指示や観測は使わない。</summary>
    private UserWorld Floating(string name, string actions, int worlds = 1)
    {
        var setup = Setup(name);
        var code = $$"""
            static void Actions(ActionSpace actions)
            {
                {{actions}}
            }
            static void Observe(Unit unit, ref Observation observation) => observation.Add(1);
            static float Reward(Unit unit) => 0;
            """;
        return new(Accelerator, setup.Unit with { Gravity = default }, code, setup.Properties with { Units = worlds, TrialTime = 100 }, _ => null, _ => null, worlds, free: true);
    }

    private void Run(UserWorld world, int decisions, params float[] actions)
    {
        using var chosen = Accelerator.Allocate1D(Enumerable.Range(0, world.Worlds).SelectMany(_ => actions).ToArray());
        using var rewards = Accelerator.Allocate1D<float>(world.Worlds);
        using var ends = Accelerator.Allocate1D<int>(world.Worlds);
        for (var i = 0; i < decisions; i++)
            world.Act(chosen.View, rewards.View, ends.View);
        Accelerator.Synchronize();
    }

    private static double Mass(string name)
    {
        var unit = Setup(name).Unit;
        var body = unit.InTreeOrder().OfType<SceneObject>().Single(o => o.Code is "Ball" or "Car");
        return BodyShapeVolume(body) * body.Trait(TraitKeys.Dynamics)!.Real("density");
    }

    private static double BodyShapeVolume(SceneObject body)
    {
        var shape = body.Trait(TraitKeys.Shape)!;
        if (shape.Text("kind") == "sphere")
            return 4.0 / 3 * Math.PI * Math.Pow(shape.Real("radius"), 3);
        var size = shape.Vector("size");
        return size.X * size.Y * size.Z;
    }

    private static Pose Of(UserWorld world, string code)
    {
        var unit = Setup(code == "Ball" ? "push-ball" : "push-car").Unit;
        var id = unit.InTreeOrder().OfType<SceneObject>().Single(o => o.Code == code).Id;
        return world.Poses().Single(p => p.Id == id).Pose;
    }

    [Fact]
    public void 押す力は行動に比例し_運動の法則どおりに物が動く()
    {
        using var world = Floating("push-ball", """actions.Push("Ball", maxForce: 4, world: true);""");
        var from = Of(world, "Ball").Position;
        Run(world, 48, 0.5f);
        var time = 48 * world.Time;
        var expected = 0.5 * 2 / Mass("push-ball") * time * time;
        Assert.InRange(Of(world, "Ball").Position.X - from.X, expected * 0.99, expected * 1.01);
        // 行動の範囲の外は、端にそろえる。数でない値は力を出さない。
        using var other = Floating("push-ball", """actions.Push("Ball", maxForce: 4, world: true);""");
        Run(other, 48, 100);
        Assert.InRange(Of(other, "Ball").Position.X - from.X, expected * 1.98, expected * 2.02);
        using var none = Floating("push-ball", """actions.Push("Ball", maxForce: 4, world: true);""");
        Run(none, 48, float.NaN);
        Assert.Equal(from.X, Of(none, "Ball").Position.X, 6);
    }

    [Fact]
    public void 回す力で向きが変わり_物の向きの力は向きに合わせて回る()
    {
        using var world = Floating("push-car", """
            actions.Push("Car", maxForce: 4);
            actions.Spin("Car", maxTorque: 0.05f);
            """);
        var from = Of(world, "Car").Position;
        Run(world, 24, 0, 1);
        var turned = Of(world, "Car").Rotation.Rotate(Vector3D.UnitX);
        Assert.True(turned.Y > 0.1, $"左へ回る: {turned}");
        Assert.InRange((Of(world, "Car").Position - from).Length, 0, 1e-3);
        // 回し止めてから押すと、今の前の向きへ進む。
        Run(world, 24, 0, -1);
        var facing = Of(world, "Car").Rotation.Rotate(Vector3D.UnitX);
        Run(world, 24, 1, 0);
        var went = (Of(world, "Car").Position - from).Normalized();
        Assert.InRange(Vector3D.Dot(went, facing), 0.99, 1.001);
    }

    [Fact]
    public void 重心から離れた点を押すと回る()
    {
        using var world = Floating("push-car", """actions.Push("Car", maxForce: 1, atY: -0.1f);""");
        Run(world, 12, 1);
        Assert.True(Of(world, "Car").Rotation.Rotate(Vector3D.UnitX).Y > 0.01);
    }

    [Fact]
    public void 押す力は_画面に出す矢印になる()
    {
        using var world = Floating("push-car", """actions.Push("Car", maxForce: 4);""");
        var unit = Setup("push-car").Unit;
        Assert.Equal(unit.Nodes.Count, Placement.Of(unit, world.Poses(), pushes: world.Pushes()).Nodes.Count);
        Run(world, 1, 1);
        var push = Assert.Single(world.Pushes());
        Assert.Equal(1, push.Strength.X, 6);
        // 軸と先端の2つ。
        Assert.Equal(unit.Nodes.Count + 2, Placement.Of(unit, world.Poses(), pushes: world.Pushes()).Nodes.Count);
    }

    [Theory]
    [InlineData("""actions.Push("Ground", maxForce: 1);""", "Ground")]
    [InlineData("""actions.Push("Nothing", maxForce: 1);""", "Nothing")]
    [InlineData("""actions.Push("Ball", maxForce: 1, x: 0);""", "向き")]
    [InlineData("""actions.Push("Ball", maxForce: 1, world: true, atX: 1);""", "atX")]
    public void 使えない指定は理由を示して断る(string actions, string reason) =>
        Assert.Contains(reason, Assert.Throws<UserCodeException>(() => Floating("push-ball", actions)).Message);

    [Fact]
    public void 関節の行動と力の行動は_並べた順で一緒に使える()
    {
        var setup = Setup("follow-angle");
        float Angle(params float[] actions)
        {
            using var world = new UserWorld(Accelerator, setup.Unit with { Gravity = default }, """
                static void Actions(ActionSpace actions)
                {
                    actions.Push("Group1", maxForce: 1, x: 1, world: true);
                    actions.Torque("Hinge1", maxTorque: 0.2f);
                }
                static void Observe(Unit unit, ref Observation observation) => observation.Add(unit.Joint("Hinge1").Angle);
                static float Reward(Unit unit) => 0;
                """, setup.Properties with { Units = 1, TrialTime = 100 }, _ => null, _ => null, 1, free: true);
            Run(world, 6, actions);
            using var seen = Accelerator.Allocate1D<float>(1);
            using var all = Accelerator.Allocate1D<float>(world.States);
            world.Observe(seen.View, all.View);
            return seen.GetAsArray1D()[0];
        }
        Assert.Equal(0, Angle(0, 0), 5);
        var (pushed, turned) = (Angle(1, 0), Angle(0, 1));
        // 重心は軸の約 0.45 m 下なので、1 N の力は、0.2 N·m のトルクの約 2 倍に効く。
        Assert.InRange(Math.Abs(pushed / turned), 1.8, 2.3);
    }

    [Fact]
    public void 学んだ動きは_グループに入れていない1つの物も持てて_持たないシーンへ呼び出せる()
    {
        var setup = Setup("push-ball");
        using var world = new UserWorld(Accelerator, setup.Unit, setup.Code, setup.Properties with { Units = 1 }, _ => null, _ => null, 1);
        using var trainer = Trainers.Create(Accelerator, world, LearningMethods.Ppo, 1);
        var (weights, statistics) = trainer.Export();
        var policy = new LearnedPolicy(setup, weights, statistics);
        var ball = setup.Unit.InTreeOrder().OfType<SceneObject>().Single(o => o.Code == "Ball");
        var held = Assert.Single(Skills.Attach(Accelerator, policy, setup.Unit, _ => null));
        Assert.Equal(ball.Id, held.Body);
        var empty = setup.Unit;
        empty = SceneEditor.Apply(empty, new SceneEdit.Delete([ball.Id])).Scene;
        var part = Assert.Single(Deployment.Missing(Accelerator, policy, empty, _ => null));
        Assert.Equal(ball.Id, Assert.Single(part.Roots));
    }

    [Fact]
    public void 実際の流体の中でも_押す力と回す力で舟が動く()
    {
        var setup = Setup("push-boat");
        using var world = new UserWorld(Accelerator, setup.Unit, setup.Code, setup.Properties with { Units = 1, Fluid = true, TrialTime = 100 }, _ => null, _ => null, 1, free: true, fluid: true);
        var boat = setup.Unit.InTreeOrder().OfType<SceneObject>().Single(o => o.Code == "Boat").Id;
        Pose Now() => world.Poses().Single(p => p.Id == boat).Pose;
        var from = Now();
        Run(world, 24, 1, 0);
        var went = Now().Position - from.Position;
        Assert.True(went.X > 0.02, $"前へ進む: {went}");
        Assert.True(Assert.Single(world.Pushes(), p => !p.Spin).Strength.X > 0.9);
        Run(world, 24, 0, 1);
        Assert.True(Now().Rotation.Rotate(Vector3D.UnitX).Y > 0.02, $"左へ回る: {Now().Rotation.Rotate(Vector3D.UnitX)}");
    }

    [Theory]
    [InlineData("push-ball")]
    [InlineData("push-car")]
    [InlineData("push-boat")]
    public void 例の学習設定は_そのまま作れる(string name)
    {
        var setup = Setup(name);
        using var world = new UserWorld(Accelerator, setup.Unit, setup.Code, setup.Properties with { Units = 2 }, _ => null, _ => null, 2);
        Assert.NotEmpty(world.Commands);
        Assert.NotEmpty(world.ActionJoints);
    }
}
