using System.Diagnostics;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Learning;
using UniPhys.Physics;
using UniPhys.Physics.Continuum;

namespace UniPhys.Bench;

/// <summary>学習の合格基準（docs/plan/M10.md）を測る。</summary>
public static class LearningVerification
{
    /// <summary>L-4: 下に垂れた振り子を立てることを学び、100 回の試しのうち何回、最後の2秒を立てたまま保つかを数える。</summary>
    public static void Pendulum(string folder, int rounds = 200, int seed = 1, string method = LearningMethods.Ppo, int every = 0)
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
        using ITrainer trainer = method == LearningMethods.Sac
            ? new SacTrainer(accelerator, world, new(Discount: 0.98, Seed: seed) { Policy = [64, 64], Critic = [64, 64] })
            : new PpoTrainer(accelerator, world, new(Steps: steps, Discount: 0.98, Entropy: 0, Seed: seed) { Policy = [64, 64], Critic = [64, 64] });
        Console.WriteLine($"デバイス: {accelerator.Name}、手法 {LearningMethods.Title(method)}、世界 {worlds} 個、{rounds} 回の学習");
        var clock = Stopwatch.StartNew();
        for (var i = 1; i <= rounds; i++)
        {
            trainer.Learn();
            var last = i == rounds;
            if (every > 0 ? i % every != 0 && !last : !last)
            {
                if (i % 20 == 0)
                    Console.WriteLine($"{i} 回目（{clock.Elapsed.TotalSeconds:F0} 秒）: 報酬 {trainer.Read().Reward:F4}");
                continue;
            }
            clock.Stop();
            Console.WriteLine($"経験 {(long)i * trainer.Steps * worlds}（{i} 回目、学習 {clock.Elapsed.TotalSeconds:F0} 秒）: 立てた試し {Standing()}/{trials}");
            if (!last)
                clock.Start();
        }
        var standing = Standing();
        Console.WriteLine($"L-4: 最後の2秒を真上から 15° 以内に保った試し {standing}/{trials}（基準は 95 以上）: {(standing >= 95 ? "合格" : "不合格")}");

        int Standing()
        {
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
            return lowest.Count(x => x > Math.Cos(Math.PI / 12));
        }
    }

    /// <summary>
    /// 安定して歩く、目指す方向へ進む、壁を避けるを順に学ぶ。各段階は、前の段階の学習結果を引き継ぐ。段階ごとに学習結果を保存し、
    /// 探る動きを付けない 32 回の試しで、転んだ回数、進んだ距離、明かりに着いた回数を数える。
    /// </summary>
    public static void Stages(string folder, int[] rounds, int units, string output, string method = LearningMethods.Ppo, bool standOnly = false)
    {
        using var devices = new ComputeDevices();
        var accelerator = devices.AcceleratorFor(DeviceRole.Physics);
        using var cpu = devices.CreateCpuAccelerator();
        Console.WriteLine($"デバイス: {accelerator.Name}、ユニット {units} 個、結果の保存先 {Path.GetFullPath(output)}-stage1〜3");
        LearnedPolicy? before = null;
        string[] names = standOnly ? ["hidden-light-quadruped-1-stand"] : ["apply-quadruped-1-walk", "apply-quadruped-2-steer", "apply-quadruped-3-avoid"];
        for (var stage = 0; stage < names.Length; stage++)
        {
            var file = $"{names[stage]}.uniphys-learn.json";
            var setup = SceneSerializer.Load(Path.Combine(folder, "learning", file), out _).Learning!;
            var p = setup.Properties with { Method = method };
            setup = setup with { Properties = p };
            using var world = new UserWorld(accelerator, setup.Unit, setup.Code, p, _ => null, _ => null, units);
            using var trainer = Trainers.Create(accelerator, world, method, p.Seed);
            if (before is not null)
                Staging.Continue(trainer, world, cpu, before, _ => null, method);
            var count = rounds[Math.Min(stage, rounds.Length - 1)];
            var clock = Stopwatch.StartNew();
            for (var i = 1; i <= count; i++)
            {
                trainer.Learn();
                if (i % Math.Max(1, count / 10) == 0)
                {
                    var progress = trainer.Read();
                    Console.WriteLine($"段階 {stage + 1}: 経験 {(long)i * trainer.Steps * units}、{i}/{count} 回目（{clock.Elapsed.TotalSeconds:F0} 秒）: 報酬 {progress.Reward:F4}、打ち切った割合 {progress.Ended:F4}、広がり {progress.Spread:F2}");
                }
            }
            var (weights, statistics) = trainer.Export();
            before = new(setup, weights, statistics) { Round = trainer.Round };
            // 画面の「引き継ぐ…」と「学習結果…」の一覧に出る形で残す。
            new LearningRecords($"{output}-stage{stage + 1}").Add(before, trainer.Round, trainer.Read().Reward);
            Try(accelerator, cpu, setup, trainer, stage + 1);
        }
    }

    private static void Try(Accelerator accelerator, Accelerator cpu, LearningSetup setup, ITrainer trainer, int stage)
    {
        const int trials = 32;
        var p = setup.Properties;
        using var test = new UserWorld(accelerator, setup.Unit, setup.Code, p with { Seed = p.Seed + 99 }, _ => null, _ => null, trials);
        var names = UserWorld.NamesOf(cpu, setup.Unit, _ => null);
        int Named(string name) => names.Bodies.Index().Single(b => b.Item == name || b.Item.EndsWith("." + name, StringComparison.Ordinal)).Index;
        int torso = Named("Torso"), lamp = Named("Lamp");
        using var seen = accelerator.Allocate1D<float>(trials * test.Observations);
        using var all = accelerator.Allocate1D<float>(trials * test.States);
        using var action = accelerator.Allocate1D<float>(trials * test.Actions);
        using var reward = accelerator.Allocate1D<float>(trials);
        using var ended = accelerator.Allocate1D<int>(trials);
        var (over, fallen, reached) = (new bool[trials], new bool[trials], new bool[trials]);
        var start = new (float X, float Y)[trials];
        var far = new double[trials];
        var steps = (int)(p.TrialTime / test.Time) - 1;
        for (var i = 0; i < steps; i++)
        {
            test.Observe(seen.View, all.View);
            accelerator.Synchronize();
            var values = all.GetAsArray1D();
            for (var w = 0; w < trials; w++)
            {
                if (over[w])
                    continue;
                (float X, float Y) At(int body) => (values[w * test.States + test.Observations + body * StateLayout.Body], values[w * test.States + test.Observations + body * StateLayout.Body + 1]);
                var me = At(torso);
                if (i == 0)
                    start[w] = me;
                far[w] = Math.Sqrt(Math.Pow(me.X - start[w].X, 2) + Math.Pow(me.Y - start[w].Y, 2));
                var light = At(lamp);
                reached[w] |= Math.Sqrt(Math.Pow(me.X - light.X, 2) + Math.Pow(me.Y - light.Y, 2)) < 0.8;
            }
            trainer.Decide(seen.View, action.View, trials);
            test.Act(action.View, reward.View, ended.View);
            accelerator.Synchronize();
            var ends = ended.GetAsArray1D();
            for (var w = 0; w < trials; w++)
            {
                fallen[w] |= !over[w] && ends[w] == (int)WorldEnd.Ended;
                over[w] |= ends[w] != 0;
            }
        }
        Console.WriteLine($"段階 {stage} の試し: 転んだ {fallen.Count(x => x)}/{trials}、始まりからの距離の平均 {far.Average():F2} m、明かりの 0.8 m 以内に着いた {reached.Count(x => x)}/{trials}");
    }

    /// <summary>L-5: 四足歩行ロボットが、指示された前向きの速さで歩くことを学び、100 回の試しで、速さの差と転んだ回数を数える。</summary>
    public static void Quadruped(string folder, int rounds = 1500, int worlds = 256, int seed = 1)
    {
        using var devices = new ComputeDevices();
        var accelerator = devices.AcceleratorFor(DeviceRole.Physics);
        static Guid Id(int n) => new($"a0000003-0000-0000-0000-{n:D12}");
        var scene = SceneSerializer.Load(Path.Combine(folder, "m2-quadruped.uniphys.json"), out _);
        var body = Id(9);
        // 左前、右前、左後、右後の、股とひざ。
        Guid[] joints = [Id(18), Id(19), Id(28), Id(29), Id(38), Id(39), Id(48), Id(49)];
        // 触れたかは、まとまりごとに分かる。足先は、すねのまとまりに入っている。
        Guid[] feet = [Id(17), Id(27), Id(37), Id(47)];
        var task = new TaskSettings(body, [.. joints.Select(j => new MovedJoint(j, JointControl.Angle, 0.5, 45))],
            [new(Observed.Turning, body, Scale: 0.25, Noise: 0.1), new(Observed.Down, body, Noise: 0.02), new(Observed.Command),
                .. joints.Select(j => new ObservedItem(Observed.Joint, j, Noise: 0.01)), .. joints.Select(j => new ObservedItem(Observed.JointRate, j, Scale: 0.05, Noise: 0.5)), new(Observed.Actions)],
            [new(Observed.Moving, body), new(Observed.Height, body), .. feet.Select(f => new ObservedItem(Observed.Touch, f))],
            [new(Rewarded.FollowSpeed, 1.5, body, Scale: 0.35), new(Rewarded.FollowTurn, 0.5, body, Scale: 0.5), new(Rewarded.Bobbing, -1, body), new(Rewarded.Rocking, -0.05, body),
                new(Rewarded.Tilt, -2, body), new(Rewarded.Effort, -2e-5), new(Rewarded.ActionChange, -0.01), .. feet.Select(f => new RewardedItem(Rewarded.AirTime, 0.5, f, Scale: 0.2))],
            [new(Ending.Tilt, body, 1), new(Ending.Below, body, 0.2)],
            new(Joint: 0.1), new((0, 1), (0, 0), (0, 0)), Time: 20);
        using var world = new TaskWorld(accelerator, new SceneBatch(scene, accelerator, _ => null, worlds), task);
        var trainer = new PpoTrainer(accelerator, world, new(Seed: seed) { Policy = [128, 128, 128], Critic = [128, 128, 128] });
        Console.WriteLine($"デバイス: {accelerator.Name}、世界 {worlds} 個、{rounds} 回の更新");
        var clock = Stopwatch.StartNew();
        for (var i = 1; i <= rounds; i++)
        {
            trainer.Learn();
            if (i % 20 == 0)
            {
                var progress = trainer.Read();
                Console.WriteLine($"{i} 回目（{clock.Elapsed.TotalSeconds:F0} 秒）: 報酬 {progress.Reward:F4}、転んだ割合 {progress.Ended:F4}");
            }
        }

        const int trials = 100;
        using var test = new TaskWorld(accelerator, new SceneBatch(scene, accelerator, _ => null, trials), task, 99);
        test.Restart(true);
        using var seen = accelerator.Allocate1D<float>(trials * test.Observations);
        using var all = accelerator.Allocate1D<float>(trials * test.States);
        using var action = accelerator.Allocate1D<float>(trials * test.Actions);
        using var reward = accelerator.Allocate1D<float>(trials);
        using var ended = accelerator.Allocate1D<int>(trials);
        var fallen = new bool[trials];
        double error = 0, speed = 0, asked = 0;
        var samples = 0;
        var count = (int)(20 / test.Time) - 1;
        for (var i = 0; i < count; i++)
        {
            test.Observe(seen.View, all.View);
            // 指示を変えた直後の 1 秒は、数えない。
            if (i * test.Time % 5 > 1)
            {
                var (values, wanted) = (all.GetAsArray1D(), new float[trials * 3]);
                accelerator.Synchronize();
                test.Commands.SubView(0, trials * 3).CopyToCPU(accelerator.DefaultStream, wanted);
                for (var w = 0; w < trials; w++)
                {
                    if (fallen[w])
                        continue;
                    var forward = values[w * test.States + test.Observations];
                    (error, speed, asked, samples) = (error + Math.Abs(forward - wanted[w * 3]), speed + forward, asked + wanted[w * 3], samples + 1);
                }
            }
            trainer.Decide(seen.View, action.View, trials);
            test.Act(action.View, reward.View, ended.View);
            var over = ended.GetAsArray1D();
            for (var w = 0; w < trials; w++)
                fallen[w] |= over[w] == (int)WorldEnd.Ended;
        }
        var (mean, standing) = (error / Math.Max(1, samples), fallen.Count(x => !x));
        Console.WriteLine($"平均の速さ {speed / Math.Max(1, samples):F2} m/s（指示の平均 {asked / Math.Max(1, samples):F2} m/s）");
        Console.WriteLine($"L-5: 速さの差の平均 {mean:F3} m/s（基準は 0.1 以内）、20 秒間倒れなかった試し {standing}/{trials}（基準は 95 以上）: {(mean <= 0.1 && standing >= 95 ? "合格" : "不合格")}");
    }
}
