using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Learning.Tests;

public sealed class CommandTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    private static LearningSetup Setup()
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder!.FullName, "UniPhys.slnx")))
            folder = folder.Parent;
        return SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "learning", "follow-angle.uniphys-learn.json"), out _).Learning!;
    }

    private const string Code = """
        static void Actions(ActionSpace actions) => actions.Torque("Hinge1", maxTorque: 1);
        static void Commands(CommandSpace commands)
        {
            commands.Value("speed", 1, 2);
            commands.Direction("heading", range: 0.5f);
            commands.Point("goal", x: 3, y: 4, height: 1);
            commands.ChangeEvery(0.05f);
        }
        static void Observe(Unit unit, ref Observation observation)
        {
            observation.Add(unit.Command("speed"));
            observation.Add(unit.Direction("heading"));
            observation.Add(unit.Point("goal"));
        }
        static float Reward(Unit unit) => unit.Command("speed");
        """;

    private UserWorld World(string code, bool free = false, int worlds = 8)
    {
        var setup = Setup();
        return new(Accelerator, setup.Unit, code, setup.Properties with { Units = worlds, TrialTime = 8 }, _ => null, _ => null, worlds, free);
    }

    private float[] Seen(UserWorld world)
    {
        using var seen = Accelerator.Allocate1D<float>(world.Worlds * world.Observations);
        using var states = Accelerator.Allocate1D<float>(world.Worlds * world.States);
        world.Observe(seen.View, states.View);
        return seen.GetAsArray1D();
    }

    private void Step(UserWorld world)
    {
        using var actions = Accelerator.Allocate1D<float>(world.Worlds);
        using var rewards = Accelerator.Allocate1D<float>(world.Worlds);
        using var ends = Accelerator.Allocate1D<int>(world.Worlds);
        actions.MemSetToZero();
        world.Act(actions.View, rewards.View, ends.View);
    }

    [Fact]
    public void 指示は範囲の中から世界ごとに選び_決めた間隔で選び直す()
    {
        using var world = World(Code);
        var first = Seen(world);
        for (var w = 0; w < 8; w++)
        {
            var row = first.AsSpan(w * 7, 7);
            Assert.InRange(row[0], 1, 2);
            Assert.Equal(1, row[1] * row[1] + row[2] * row[2], 4);
            Assert.InRange(MathF.Atan2(row[2], row[1]), -0.5f, 0.5f);
            Assert.InRange(row[4], -3, 3);
            Assert.InRange(row[5], -4, 4);
            Assert.Equal(1, row[6]);
        }
        Assert.True(first.Chunk(7).Select(r => r[0]).Distinct().Count() > 1);
        // 判断は 1/48 秒ごと。0.05 秒は 2 回分。
        Step(world);
        Assert.Equal(first, Seen(world));
        Step(world);
        Assert.NotEqual(first, Seen(world));
    }

    [Fact]
    public void 動かす時は人が与えた値を使い_範囲の外は端にそろえる()
    {
        using var world = World(Code, free: true, worlds: 1);
        Assert.Equal([1.5f, 1, 0, 0, 1.5f, 0, 1], Seen(world));
        var board = new CommandBoard();
        board.Offer(world.Commands.Select(c => ("", c)));
        Assert.True(board.Give("", "speed", 9));
        Assert.True(board.Give("", "goal", -1, 2, 5));
        Assert.False(board.Give("", "none", 1));
        Assert.False(board.Give("", "speed", float.NaN));
        board.Apply(world, "");
        Step(world);
        Step(world);
        Step(world);
        Assert.Equal([2, 1, 0, 0, -1, 2, 1], Seen(world));
        // 作り直しても、与えた値は残る。
        board.Offer(world.Commands.Select(c => ("", c)));
        Assert.Equal(2, board.States[0].Value.X);
    }

    [Fact]
    public void 決めていない指示と種類の違う読み方は_行を示して断る()
    {
        var unknown = Assert.Throws<UserCodeException>(() => World(Code.Replace("unit.Command(\"speed\"));", "unit.Command(\"sped\"));"), worlds: 1));
        Assert.Contains("sped", unknown.Message);
        Assert.Throws<UserCodeException>(() => World(Code.Replace("unit.Direction(\"heading\")", "unit.Point(\"heading\")"), worlds: 1));
    }

    [Fact]
    public void 目標の場所と向きには_画面に出す印を置く()
    {
        using var world = World(Code, free: true, worlds: 1);
        var unit = Setup().Unit;
        var placed = Placement.Of(unit, world.Poses(), world.Commands.Zip(world.Given(), (c, v) => (c, v, world.MovedBodies.FirstOrDefault())));
        // 場所は球1つ、向きは棒と球。数の指示には印が無い。
        Assert.Equal(unit.Nodes.Count + 3, placed.Nodes.Count);
    }

    [Theory]
    [InlineData("follow-angle")]
    [InlineData("follow-command-quadruped")]
    public void 例の学習設定は_そのまま作れる(string name)
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder!.FullName, "UniPhys.slnx")))
            folder = folder.Parent;
        var setup = SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "learning", $"{name}.uniphys-learn.json"), out _).Learning!;
        using var world = new UserWorld(Accelerator, setup.Unit, setup.Code, setup.Properties with { Units = 2 }, _ => null, _ => null, 2);
        Assert.NotEmpty(world.Commands);
    }
}
