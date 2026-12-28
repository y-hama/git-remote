using System.Diagnostics;
using System.Text.Json;
using System.Text.Json.Serialization;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Learning;

namespace UniPhys.Bench;

/// <summary>
/// ばらつきを入れて学んだ方策と、入れずに学んだ方策を、同じ条件で試して比べる。何を入れ、どの条件で試すかは、すべてファイルが決める。
/// </summary>
public static class RobustnessVerification
{
    /// <param name="Name">条件の名前。</param>
    public sealed record Condition(string Name, IReadOnlyList<Variation> Variations);
    /// <param name="Train">ばらつきを入れて学ぶ時のばらつき。</param>
    /// <param name="Conditions">試す条件。</param>
    public sealed record Plan(IReadOnlyList<Variation> Train, IReadOnlyList<Condition> Conditions);

    public static void Run(LearningSetup setup, string planFile, int rounds, int seeds, int units)
    {
        var plan = JsonSerializer.Deserialize<Plan>(File.ReadAllText(planFile),
            new JsonSerializerOptions(JsonSerializerDefaults.Web) { Converters = { new JsonStringEnumConverter() } })!;
        using var devices = new ComputeDevices();
        var accelerator = devices.AcceleratorFor(DeviceRole.Physics);
        Console.WriteLine($"デバイス: {accelerator.Name}、{rounds} 回、乱数の種 {seeds} 通り");
        string[] names = ["ばらつき無しで学習", "ばらつき有りで学習"];
        var scores = new double[2, plan.Conditions.Count];
        for (var seed = 1; seed <= seeds; seed++)
            for (var kind = 0; kind < 2; kind++)
            {
                var p = setup.Properties with { Seed = seed, Units = units > 0 ? units : setup.Properties.Units };
                var variations = kind == 0 ? [] : plan.Train;
                using var world = new UserWorld(accelerator, setup.Unit, setup.Code, p, _ => null, _ => null, p.Units, variations: variations);
                using var trainer = Trainers.Create(accelerator, world, p.Method, p.Seed);
                var clock = Stopwatch.StartNew();
                for (var i = 1; i <= rounds; i++)
                {
                    trainer.Learn();
                    if (i % Math.Max(1, rounds / 5) == 0)
                        Console.WriteLine($"種 {seed} {names[kind]}: {i}/{rounds} 回（{clock.Elapsed.TotalSeconds:F0} 秒）報酬 {trainer.Read().Reward:F4}");
                }
                foreach (var (at, condition) in plan.Conditions.Index())
                {
                    var score = Try(accelerator, setup, p with { Seed = 1000 + seed }, condition.Variations, trainer);
                    scores[kind, at] += score / seeds;
                    Console.WriteLine($"種 {seed} {names[kind]} / {condition.Name}: {score:F5}");
                }
            }
        Console.WriteLine();
        Console.WriteLine($"| 条件 | {names[0]} | {names[1]} |");
        Console.WriteLine("| --- | --- | --- |");
        foreach (var (at, condition) in plan.Conditions.Index())
            Console.WriteLine($"| {condition.Name} | {scores[0, at]:F5} | {scores[1, at]:F5} |");
    }

    /// <summary>探る動きを付けない試しの、1回の判断の報酬の平均。</summary>
    private static double Try(Accelerator accelerator, LearningSetup setup, LearningProperties p, IReadOnlyList<Variation> variations, ITrainer trainer)
    {
        const int trials = 100;
        using var test = new UserWorld(accelerator, setup.Unit, setup.Code, p, _ => null, _ => null, trials, variations: variations);
        using var seen = accelerator.Allocate1D<float>(trials * test.Observations);
        using var all = accelerator.Allocate1D<float>(trials * test.States);
        using var action = accelerator.Allocate1D<float>(trials * test.Actions);
        using var reward = accelerator.Allocate1D<float>(trials);
        using var ended = accelerator.Allocate1D<int>(trials);
        var over = new bool[trials];
        double sum = 0;
        var steps = (int)(p.TrialTime / test.Time) - 1;
        for (var i = 0; i < steps; i++)
        {
            test.Observe(seen.View, all.View);
            trainer.Decide(seen.View, action.View, trials);
            test.Act(action.View, reward.View, ended.View);
            accelerator.Synchronize();
            var (ends, rewards) = (ended.GetAsArray1D(), reward.GetAsArray1D());
            for (var w = 0; w < trials; w++)
            {
                if (!over[w])
                    sum += rewards[w];
                over[w] |= ends[w] != 0;
            }
        }
        // 途中で打ち切られた試しは、残りの報酬が無いものとして数える。
        return sum / ((double)trials * steps);
    }
}
