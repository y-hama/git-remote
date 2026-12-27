using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Learning.Tests;

/// <summary>学習結果の応用と、学習の計画（D-267）。</summary>
public sealed class TransferTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    internal static string Folder
    {
        get
        {
            var folder = new DirectoryInfo(AppContext.BaseDirectory);
            while (!File.Exists(Path.Combine(folder!.FullName, "UniPhys.slnx")))
                folder = folder.Parent;
            return Path.Combine(folder.FullName, "scenes", "learning");
        }
    }

    private static LearningPlan Plan() => LearningPlan.Load(Path.Combine(Folder, "apply-quadruped.uniphys-plan.json"));

    private UserWorld World(LearningSetup setup, string? code = null) => new(Accelerator, setup.Unit, code ?? setup.Code, setup.Properties, _ => null, _ => null, 4);

    private static PpoTrainer Trainer(Accelerator accelerator, UserWorld world, int seed) =>
        new(accelerator, world, new(Steps: 4, Seed: seed) { Policy = [16], Critic = [16] });

    private float[] Act(PpoTrainer trainer, float[] observation, int actions)
    {
        using var seen = Accelerator.Allocate1D(observation);
        using var to = Accelerator.Allocate1D<float>(actions);
        trainer.Decide(seen.View, to.View, 1);
        Accelerator.Synchronize();
        return to.GetAsArray1D();
    }

    /// <summary>後の段階で値を足しても、引き継いだ直後の動きは前の段階と同じ。</summary>
    [Theory]
    [InlineData(0, 35, 37)]
    [InlineData(1, 37, 69)]
    public void 値を足した段階へ引き継ぐと初めの動きは変わらない(int stage, int before, int after)
    {
        var (old, next) = (Plan().Setups[stage], Plan().Setups[stage + 1]);
        using var first = World(old);
        using var teacher = Trainer(Accelerator, first, 1);
        teacher.Learn();
        var (weights, statistics) = teacher.Export();

        using var second = World(next);
        Assert.Equal((before, after), (first.Observations, second.Observations));
        using var student = Trainer(Accelerator, second, 2);
        Transfer.Continue(student, second, Accelerator, new(old, weights, statistics), _ => null);

        var seen = Enumerable.Range(0, after).Select(i => 0.1f * (i % 7)).ToArray();
        // 足し算の順で、丸めの分だけ違うことがある。
        Assert.All(Act(teacher, seen[..before], first.Actions).Zip(Act(student, seen, second.Actions)), p => Assert.Equal(p.First, p.Second, 1e-5f));

        // 初めの数回は、方策を変えない。
        var carried = student.Export().Weights;
        for (var i = 0; i < PpoTrainer.Warmup; i++)
            student.Learn();
        Assert.Equal(carried, student.Export().Weights);
        student.Learn();
        Assert.NotEqual(carried, student.Export().Weights);
    }

    /// <summary>名前を付けたまとまりは途中に入れても、行動は順を変えても、同じ呼び名どうしが引き継がれる。</summary>
    [Fact]
    public void 値と行動は呼び名と関節の名前で対応づく()
    {
        var walk = Plan().Setups[0];
        var lines = walk.Code.Split('\n').ToList();
        var moved = lines.First(l => l.Contains("s.Angle("));
        lines.Remove(moved);
        lines.Insert(lines.FindIndex(l => l.Contains("s.Vary(")), moved);
        var code = string.Join('\n', lines).Replace("o.Add(body.Down);", "o.Group(\"height\");\n    o.Add(body.Position.Z);\n    o.Group(\"\");\n    o.Add(body.Down);");
        using var first = World(walk);
        using var second = World(walk, code);
        Assert.NotEqual(first.ActionJoints, second.ActionJoints);
        var inputs = Transfer.Matches(first.ObservationNames(), second.ObservationNames());
        Assert.Single(inputs, -1);
        using var teacher = Trainer(Accelerator, first, 1);
        using var student = Trainer(Accelerator, second, 2);
        var (weights, statistics) = teacher.Export();
        Transfer.Continue(student, second, Accelerator, new(walk, weights, statistics), _ => null);

        var seen = Enumerable.Range(0, first.Observations).Select(i => 0.1f * (i % 7)).ToArray();
        var joints = first.ActionJoints.ToList();
        var order = second.ActionJoints.Select(j => joints.IndexOf(j)).ToArray();
        // 前の行動の値は関節の名前で対応づくので、行動の順の入れ替えに合わせて並ぶ。
        var given = inputs.Select(i => i < 0 ? 9f : seen[i]).ToArray();
        var expected = Act(teacher, seen, first.Actions);
        Assert.All(Act(student, given, second.Actions).Index(), a => Assert.Equal(expected[order[a.Index]], a.Item, 1e-5f));
    }

    [Fact]
    public void 計画は引き継ぐ元を段階の名前で指せる()
    {
        var plan = Plan();
        Assert.Equal([-1, 0, 1], Enumerable.Range(0, plan.Stages.Count).Select(plan.Source));
        var branched = plan with { Stages = [plan.Stages[0], plan.Stages[1] with { From = "" }, plan.Stages[2] with { From = plan.Stages[0].Name }] };
        Assert.Equal([-1, -1, 0], Enumerable.Range(0, 3).Select(branched.Source));

        var path = Path.GetTempFileName();
        File.WriteAllText(path, """{"stages":[{"name":"a","setup":"x.uniphys-learn.json","rounds":1,"from":"無い段階"}]}""");
        var e = Assert.Throws<UserCodeException>(() => LearningPlan.Load(path));
        Assert.Contains("前の段階の名前", e.Message);
        File.Delete(path);
    }
}

/// <summary>同梱の学習の計画は、どれも読めて、学習と試しのコードをそのユニットで使える。題材ごとの確かめ方は、ファイルが持つ。</summary>
public sealed class ShippedPlanTests
{
    public static TheoryData<string> Plans()
    {
        var files = new TheoryData<string>();
        foreach (var file in Directory.GetFiles(TransferTests.Folder, "*" + LearningPlan.Extension))
            files.Add(Path.GetFileName(file));
        return files;
    }

    [Theory]
    [MemberData(nameof(Plans))]
    public void 同梱の計画の学習と試しは同じ見せる値と行動を持つ(string file)
    {
        var plan = LearningPlan.Load(Path.Combine(TransferTests.Folder, file));
        using var devices = new ComputeDevices();
        using var accelerator = devices.CreateCpuAccelerator();
        foreach (var (setup, check) in plan.Setups.Zip(plan.Checks))
        {
            (int Observations, int Actions) Size(LearningSetup s)
            {
                using var world = new UserWorld(accelerator, s.Unit, s.Code, s.Properties, _ => null, _ => null, 1);
                return (world.Observations, world.Actions);
            }
            Assert.Equal(Size(setup), Size(check));
        }
    }
}
