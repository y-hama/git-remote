using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Learning.Tests;

/// <summary>水中を泳ぐ学習ユニット（scenes/learning/swimmer.uniphys-learn.json）。</summary>
public sealed class SwimmerTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    private static LearningSetup Load()
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder!.FullName, "UniPhys.slnx")))
            folder = folder.Parent;
        return SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "learning", "swimmer.uniphys-learn.json"), out _).Learning!;
    }

    private UserWorld World(LearningSetup setup, int worlds, bool fluid) =>
        new(Accelerator, setup.Unit, setup.Code, setup.Properties, _ => null, _ => null, worlds, free: fluid, fluid: fluid);

    [Fact]
    public void 式の水で学習を1回進められる()
    {
        var setup = Load();
        using var world = World(setup, 8, false);
        Assert.Equal(2, world.Actions);
        using var trainer = new PpoTrainer(Accelerator, world, new(Steps: 8) { Policy = [16], Critic = [16] });
        trainer.Learn();
        Assert.True(double.IsFinite(trainer.Read().Reward));
    }

    /// <summary>尾を同じように振った時の、実際の流体と式の水の動きを比べて記録する。</summary>
    [Fact]
    public void 実際の流体と式の水の両方で泳ぐ動きを解ける()
    {
        var setup = Load();
        using var formula = new UserWorld(Accelerator, setup.Unit, setup.Code, setup.Properties, _ => null, _ => null, 1, free: true);
        using var real = World(setup, 1, true);
        Assert.True(formula.Wet);
        var steps = 0;
        using var actions = Accelerator.Allocate1D<float>(2);
        using var rewards = Accelerator.Allocate1D<float>(1);
        using var ends = Accelerator.Allocate1D<int>(1);
        var watch = System.Diagnostics.Stopwatch.StartNew();
        for (; steps < 60 && watch.Elapsed.TotalSeconds < 12; steps++)
        {
            var t = steps * 0.05;
            actions.CopyFromCPU([(float)Math.Sin(6.28 * t), (float)Math.Sin(6.28 * t - 1.5)]);
            foreach (var world in new[] { formula, real })
                world.Act(actions.View, rewards.View, ends.View);
            var (a, _) = formula.Posture();
            var (b, _) = real.Posture();
            if (steps % 5 == 4)
                Console.WriteLine($"t={t + 0.05:F2} formula={a.X:F3},{a.Y:F3},{a.Z:F3} fluid={b.X:F3},{b.Y:F3},{b.Z:F3} wall={watch.Elapsed.TotalSeconds:F1}");
            Assert.True(double.IsFinite(a.X) && double.IsFinite(b.X));
        }
    }

    [Fact]
    public void 学習結果を引き継いで実際の流体で追加の学習を進められる()
    {
        var setup = Load();
        // 試しを2回の判断で終わらせて、流体の世界を作り直すところまで通す。
        var properties = setup.Properties with { TrialTime = 0.04, Fluid = true };
        using var world = new UserWorld(Accelerator, setup.Unit, setup.Code, properties, _ => null, _ => null, 1, fluid: true);
        var (start, _) = world.Posture();
        var settings = new PpoSettings(Steps: 4) { Policy = [16], Critic = [16] };
        using var trainer = new PpoTrainer(Accelerator, world, settings);
        trainer.Continue(trainer.Export());
        trainer.Learn();
        Assert.True(double.IsFinite(trainer.Read().Reward));
        // 4回の判断の終わりは、2回目の試しの終わりなので、始まりの位置に戻っている。
        Assert.True((world.Posture().Center - start).Length < 1e-4);
    }

    /// <summary>重りを持つ中立の体は、流体の計算で動かさずに置くと、沈まず傾かない。</summary>
    [Fact]
    public void 動かさない泳ぐロボットは流体の計算で沈まず傾かない()
    {
        var setup = Load();
        using var world = World(setup, 1, true);
        using var actions = Accelerator.Allocate1D<float>(2);
        using var rewards = Accelerator.Allocate1D<float>(1);
        using var ends = Accelerator.Allocate1D<int>(1);
        actions.MemSetToZero();
        var (start, _) = world.Posture();
        for (var i = 0; i < 48; i++)
            world.Act(actions.View, rewards.View, ends.View);
        var (end, turn) = world.Posture();
        var forward = turn.Rotate(new Vector3D(1, 0, 0));
        var side = turn.Rotate(new Vector3D(0, 1, 0));
        Assert.InRange(end.Z - start.Z, -0.01, 0.01);
        Assert.InRange(forward.Z, -0.05, 0.05);
        Assert.InRange(side.Z, -0.05, 0.05);
    }

    /// <summary>採点で読む関節の速さは、判断の区切りの間に曲がった角度 ÷ 時間。区切りの瞬間の値ではない（D-376）。</summary>
    [Fact]
    public void 採点で読む関節の速さは区切りの間の平均()
    {
        var setup = Load();
        var line = setup.Code.Split('\n').First(l => l.Contains("return 4 * head.Velocity.X"));
        float[] Scores(string value)
        {
            using var world = new UserWorld(Accelerator, setup.Unit, setup.Code.Replace(line, $"return u.Joint(\"Neck\").{value};"), setup.Properties with { Fluid = false }, _ => null, _ => null, 1);
            using var actions = Accelerator.Allocate1D<float>(2);
            using var rewards = Accelerator.Allocate1D<float>(1);
            using var ends = Accelerator.Allocate1D<int>(1);
            return [.. Enumerable.Range(0, 12).Select(i =>
            {
                actions.CopyFromCPU(new[] { i / 3 % 2 == 0 ? 1f : -1f, 0f });
                world.Act(actions.View, rewards.View, ends.View);
                return rewards.GetAsArray1D()[0];
            })];
        }
        var (angle, rate) = (Scores("Angle"), Scores("Rate"));
        var interval = setup.Properties.Every / 240f;
        Assert.Contains(rate, r => Math.Abs(r) > 0.5f);
        for (var i = 1; i < angle.Length; i++)
            Assert.InRange(rate[i] - (angle[i] - angle[i - 1]) / interval, -0.05f, 0.05f);
    }

    [Fact]
    public void 流体で学ぶ設定は保存して読み込める()
    {
        var scene = Scene.Create() with { Learning = Load() with { Properties = Load().Properties with { Fluid = true } } };
        Assert.True(SceneSerializer.Deserialize(SceneSerializer.Serialize(scene)).Learning!.Properties.Fluid);
    }
}
