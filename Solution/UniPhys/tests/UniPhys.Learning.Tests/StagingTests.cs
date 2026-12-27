using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Learning.Tests;

/// <summary>段階的な学習（D-267）。</summary>
public sealed class StagingTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    private static LearningSetup Load(string name)
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder!.FullName, "UniPhys.slnx")))
            folder = folder.Parent;
        return SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "learning", $"hidden-light-quadruped{name}.uniphys-learn.json"), out _).Learning!;
    }

    private UserWorld World(LearningSetup setup, string? code = null) => new(Accelerator, setup.Unit, code ?? setup.Code, setup.Properties, _ => null, _ => null, 4);

    private static PpoTrainer Trainer(Accelerator accelerator, UserWorld world, int seed) =>
        new(accelerator, world, new(Steps: 4, Seed: seed) { Policy = [16], Critic = [16] });

    /// <summary>3つの段階は、行動、画像の処理、観測が同じで、違うのはやり直し方と報酬だけ。違うと引き継げない。</summary>
    [Theory]
    [InlineData("-1-stand")]
    [InlineData("-2-walk")]
    public void 段階の学習設定は行動と観測が同じ(string name)
    {
        static string Part(string code, string from, string to)
        {
            var at = code.IndexOf(from, StringComparison.Ordinal);
            return code[at..code.IndexOf(to, at, StringComparison.Ordinal)];
        }
        var (stage, last) = (Load(name).Code, Load("").Code);
        Assert.Equal(Part(last, "static void Setup", "s.Vary"), Part(stage, "static void Setup", "s.Vary"));
        Assert.Equal(Part(last, "// 目の画像を", "// 自分から明かりへの"), Part(stage, "// 目の画像を", "static float Reward"));
    }

    [Fact]
    public void 前の段階の方策を引き継ぎ初めの数回は方策を変えない()
    {
        var (stand, walk) = (Load("-1-stand"), Load("-2-walk"));
        using var first = World(stand);
        using var teacher = Trainer(Accelerator, first, 1);
        teacher.Learn();
        var (weights, statistics) = teacher.Export();

        using var second = World(walk);
        using var student = Trainer(Accelerator, second, 2);
        Staging.Continue(student, second, Accelerator, new(stand, weights, statistics), _ => null);
        var carried = student.Export().Weights;
        // 網の重みはそのまま。最後の行動の数の分（試す広がり）は、下限まで広げることがある。
        var network = carried.Length - second.Actions;
        Assert.Equal(weights[..network], carried[..network]);
        Assert.All(carried[network..], s => Assert.True(s >= Math.Log(0.5) - 1e-6));
        for (var i = 0; i < PpoTrainer.Warmup; i++)
            student.Learn();
        Assert.Equal(carried, student.Export().Weights);
        student.Learn();
        Assert.NotEqual(carried, student.Export().Weights);
    }

    [Fact]
    public void 観測の数が違う学習結果は引き継げない()
    {
        var stand = Load("-1-stand");
        using var first = World(stand);
        using var teacher = Trainer(Accelerator, first, 1);
        var (weights, statistics) = teacher.Export();

        var code = stand.Code.Replace("o.Add(body.Down);", "o.Add(body.Down);\n    o.Add(body.Position.Z);");
        Assert.NotEqual(stand.Code, code);
        using var second = World(stand, code);
        using var student = Trainer(Accelerator, second, 1);
        var e = Assert.Throws<UserCodeException>(() => Staging.Continue(student, second, Accelerator, new(stand, weights, statistics), _ => null));
        Assert.Contains("方策に見せる値の数", e.Message);
    }
}
