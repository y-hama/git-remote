using System.Diagnostics;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Learning;

namespace UniPhys.Bench;

/// <summary>
/// 学習を画面なしで実行して確かめる。何を学ばせ、何を不合格とするかは、すべて学習の計画と学習設定のファイルが決め、ここには題材を書かない。
/// </summary>
public static class LearningVerification
{
    /// <summary>
    /// 学習の計画の段階を順に学ぶ。段階ごとに学習結果を保存し、探る動きを付けない 100 回の試しで、
    /// 途中で打ち切られた回数と、1回の判断の報酬の平均を出す。何を学ぶかは、計画の学習設定が決める。
    /// </summary>
    public static void Plan(LearningPlan plan, int units, string output, string method = LearningMethods.Ppo)
    {
        using var devices = new ComputeDevices();
        var accelerator = devices.AcceleratorFor(DeviceRole.Physics);
        using var cpu = devices.CreateCpuAccelerator();
        Console.WriteLine($"デバイス: {accelerator.Name}、結果の保存先 {Path.GetFullPath(output)}-段階の番号");
        var results = new List<LearnedPolicy>();
        foreach (var (stage, part) in plan.Stages.Index())
        {
            var setup = plan.Setups[stage];
            var p = setup.Properties with { Method = method, Units = units > 0 ? units : setup.Properties.Units };
            setup = setup with { Properties = p };
            using var world = new UserWorld(accelerator, setup.Unit, setup.Code, p, _ => null, _ => null, p.Units, variations: setup.Variations);
            using var trainer = Trainers.Create(accelerator, world, method, p.Seed);
            if (plan.Source(stage) is >= 0 and var source)
                Transfer.Continue(trainer, world, cpu, results[source], _ => null, method);
            var clock = Stopwatch.StartNew();
            Console.WriteLine($"段階 {stage + 1}: {part.Name}（ユニット {p.Units} 個、{part.Rounds} 回）");
            for (var i = 1; i <= part.Rounds; i++)
            {
                trainer.Learn();
                if (i % Math.Max(1, part.Rounds / 10) == 0)
                {
                    var progress = trainer.Read();
                    Console.WriteLine($"段階 {stage + 1}: 経験 {(long)i * trainer.Steps * p.Units}、{i}/{part.Rounds} 回目（{clock.Elapsed.TotalSeconds:F0} 秒）: 報酬 {progress.Reward:F4}、打ち切った割合 {progress.Ended:F4}、広がり {progress.Spread:F2}");
                }
            }
            var (weights, statistics) = trainer.Export();
            results.Add(new(setup, weights, statistics) { Round = trainer.Round });
            // 画面の「引き継ぐ…」と「学習結果…」の一覧に出る形で残す。
            new LearningRecords($"{output}-{stage + 1}").Add(results[^1], trainer.Round, trainer.Read().Reward);
            // 手法と世界の数の指定は学習にだけ使うので、試しの設定は、そのままでよい。
            Try(accelerator, plan.Checks.Count > 0 ? plan.Checks[stage] : setup, trainer, stage + 1);
        }
    }

    private static void Try(Accelerator accelerator, LearningSetup setup, ITrainer trainer, int stage)
    {
        const int trials = 100;
        var p = setup.Properties;
        using var test = new UserWorld(accelerator, setup.Unit, setup.Code, p with { Seed = p.Seed + 99 }, _ => null, _ => null, trials);
        using var seen = accelerator.Allocate1D<float>(trials * test.Observations);
        using var all = accelerator.Allocate1D<float>(trials * test.States);
        using var action = accelerator.Allocate1D<float>(trials * test.Actions);
        using var reward = accelerator.Allocate1D<float>(trials);
        using var ended = accelerator.Allocate1D<int>(trials);
        var (over, stopped) = (new bool[trials], new bool[trials]);
        double sum = 0;
        var count = 0;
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
                if (over[w])
                    continue;
                (sum, count) = (sum + rewards[w], count + 1);
                stopped[w] = ends[w] == (int)WorldEnd.Ended;
                over[w] = ends[w] != 0;
            }
        }
        Console.WriteLine($"段階 {stage} の試し: 途中で打ち切り {stopped.Count(x => x)}/{trials}、1回の判断の報酬の平均 {sum / Math.Max(1, count):F4}");
    }
}
