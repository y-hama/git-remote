using System.Diagnostics;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Learning;
using UniPhys.Physics.Continuum;

namespace UniPhys.Bench;

/// <summary>学習の合格基準（docs/plan/M10.md）を測る。</summary>
public static class LearningVerification
{
    /// <summary>L-4: 下に垂れた振り子を立てることを学び、100 回の試しのうち何回、最後の2秒を立てたまま保つかを数える。</summary>
    public static void Pendulum(string folder, int rounds = 200, int seed = 1)
    {
        using var devices = new ComputeDevices();
        var accelerator = devices.AcceleratorFor(DeviceRole.Physics);
        static Guid Id(int n) => new($"d0000001-0000-0000-0000-{n:D12}");
        var (arm, hinge) = (Id(4), Id(7));
        var scene = SceneSerializer.Load(Path.Combine(folder, "m10-pendulum.uniphys.json"), out _);
        const int worlds = 128, steps = 64, trials = 100;
        const double length = 8;
        var task = new TaskSettings(arm, [new(hinge, JointControl.Torque, 5, 5)],
            [new(Observed.JointCircle, hinge), new(Observed.JointRate, hinge, Scale: 0.2)], [],
            [new(Rewarded.JointAim, 1, hinge, Aim: Math.PI), new(Rewarded.JointRate, -0.005, hinge), new(Rewarded.Effort, -0.001)],
            [], new(Joint: Math.PI), Time: length);
        using var world = new TaskWorld(accelerator, new SceneBatch(scene, accelerator, _ => null, worlds), task);
        var trainer = new PpoTrainer(accelerator, world, new(Steps: steps, Discount: 0.98, Entropy: 0, Seed: seed) { Policy = [64, 64], Critic = [64, 64] });
        Console.WriteLine($"デバイス: {accelerator.Name}、世界 {worlds} 個、{rounds} 回の更新");
        var clock = Stopwatch.StartNew();
        for (var i = 1; i <= rounds; i++)
        {
            trainer.Learn();
            if (i % 20 == 0)
                Console.WriteLine($"{i} 回目（{clock.Elapsed.TotalSeconds:F0} 秒）: 報酬 {trainer.Read().Reward:F4}");
        }

        using var test = new TaskWorld(accelerator, new SceneBatch(scene, accelerator, _ => null, trials), task, 99);
        test.Restart(true);
        using var seen = accelerator.Allocate1D<float>(trials * 3);
        using var teacher = accelerator.Allocate1D<float>(trials * 3);
        using var action = accelerator.Allocate1D<float>(trials);
        using var reward = accelerator.Allocate1D<float>(trials);
        using var ended = accelerator.Allocate1D<int>(trials);
        // 振り子の向き（下から測った角度の余弦）の符号を変え、真上からの余弦にする。最後の2秒で最も低い値を覚える。
        var lowest = Enumerable.Repeat(1.0, trials).ToArray();
        var count = (int)(length / test.Time) - 1;
        for (var i = 0; i < count; i++)
        {
            test.Observe(seen.View, teacher.View);
            if (i > count - (int)(2 / test.Time))
            {
                var values = seen.GetAsArray1D();
                for (var w = 0; w < trials; w++)
                    lowest[w] = Math.Min(lowest[w], -values[w * 3]);
            }
            trainer.Decide(seen.View, action.View, trials);
            test.Act(action.View, reward.View, ended.View);
        }
        var standing = lowest.Count(x => x > Math.Cos(Math.PI / 12));
        Console.WriteLine($"L-4: 最後の2秒を真上から 15° 以内に保った試し {standing}/{trials}（基準は 95 以上）: {(standing >= 95 ? "合格" : "不合格")}");
    }
}
