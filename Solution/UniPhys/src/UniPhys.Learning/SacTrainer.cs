using UniPhys.Compute;
using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Physics;

namespace UniPhys.Learning;

/// <summary>SAC の学び方の決まり。</summary>
/// <param name="Steps">1回の学習で、世界ごとに何回判断して経験を集めるか。</param>
/// <param name="Updates">判断1回（すべての世界）ごとに、重みを何回直すか。大きいほど、少ない経験で学び、計算は増える。</param>
/// <param name="Batch">重みを1回直す時に、思い出す経験の数。</param>
/// <param name="Memory">覚えておく経験の数の上限。超えたら、古いものから忘れる。</param>
/// <param name="Discount">1回先の報酬を、今の何倍とみなすか。</param>
/// <param name="Ahead">何回先までの実際の報酬を使ってから、評価の網の予想を足すか。</param>
/// <param name="Follow">目標に使う評価の網を、1回の直しで、今の網へどれだけ近づけるか。</param>
/// <param name="Temperature">いろいろな行動を試す強さの、初めの値。学びながら自動で変える。</param>
/// <param name="Start">初めに、でたらめな行動で集める経験の数。</param>
public sealed record SacSettings(int Steps = 8, int Updates = 8, int Batch = 256, int Memory = 500_000, double Discount = 0.99, int Ahead = 3,
    double Follow = 0.05, double Rate = 1e-3, double Temperature = 0.01, int Start = 2000, int Seed = 1)
{
    public IReadOnlyList<int> Policy { get; init; } = [256, 256];
    public IReadOnlyList<int> Critic { get; init; } = [256, 256];
}

/// <summary>過去の経験を繰り返し使って、方策を良くする（SAC。Haarnoja ほか、2018）。</summary>
/// <remarks>
/// 行動は tanh(平均 + 広がり × 乱数)。評価の網は2つ持ち、低い方を信じる。経験も網も、デバイスのメモリに置いたままにする。
/// 時間の区切りで終わった回は、次の様子が分からないので、学習に使わない。
/// 評価の網が覚える値の大きさをそろえるため、報酬は、今までの大きさ（2乗の平均の平方根）で割ってから使う。1つのスレッドから使う。
/// </remarks>
public sealed class SacTrainer : ITrainer
{
    private const float leastLog = -5, mostLog = 1;
    /// <summary>前の学習結果を引き継いだ後、方策を変えずに、評価の網だけを学ぶ回数。</summary>
    public const int Warmup = 5;

    private readonly ILearningWorld world;
    private readonly SacSettings settings;
    private readonly Algebra<float, Fp32> algebra;
    private readonly Network<float, Fp32> policy;
    private readonly Network<float, Fp32>[] critics, targets;
    private readonly Optimizer<float, Fp32> policyOptimizer;
    private readonly Optimizer<float, Fp32>[] criticOptimizers;
    private readonly Normalizer policyInputs, criticInputs;
    private readonly Network<float, Fp32>.Workspace policyWork;
    private readonly Network<float, Fp32>.Workspace[] criticWork, targetWork;
    private readonly List<MemoryBuffer> buffers = [];
    private readonly ReplayViews replay;
    private readonly ArrayView<float> observed, stated, seen, rawObservations, rawStates, observations, states, nextObservations, nextStates;
    private readonly ArrayView<float> inputs, nextInputs, actions, chances, noise, goals, weights, slopes, work, rate, temperature, record, sums, parts, one, power;
    private readonly ArrayView<int> picked;
    private readonly int worlds, slots, batch;
    private readonly Action<Index1D, uint, uint, int, ArrayView<float>, ArrayView<float>> explore, uniform;
    private readonly Action<Index1D, int, ArrayView<float>, ArrayView<float>> squash;
    private readonly Action<Index1D, Pick, ArrayView<int>> choose;
    private readonly Action<Index1D, int, int, ArrayView<int>, ArrayView<float>, ArrayView<float>> take;
    private readonly Action<Index1D, Pick, ReplayViews, ArrayView<int>, ArrayView<float>> next;
    private readonly Action<Index1D, int, int, ArrayView<float>, ArrayView<float>, ArrayView<float>> join;
    private readonly Action<Index1D, Pick, ArrayView<int>, ArrayView<float>, ArrayView<float>> own;
    private readonly Action<Index1D, int, uint, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>> sample;
    private readonly Action<Index1D, Pick, ReplayViews, ArrayView<int>, TargetViews> aim;
    private readonly Action<Index1D, float, ReplayViews, ArrayView<int>, TargetViews> correct;
    private readonly Action<Index1D, ArrayView<float>> ones;
    private readonly Action<Index1D, int, int, float, ArrayView<float>, ActorViews> steer;
    private readonly Action<Index1D, float, ArrayView<float>, ArrayView<float>> follow;
    private readonly Action<Index1D, float, float, int, ArrayView<float>, ArrayView<float>> heat;
    private readonly Action<Index1D, ArrayView<float>, ArrayView<int>, ArrayView<float>> measure;
    private readonly Action<Index1D, float, ArrayView<float>> fill;
    private readonly Action<Index1D, float, ArrayView<float>, ArrayView<float>> gauge;
    private long written, gathered;
    private uint moves, updates;
    private int held;
    private bool continued;

    /// <param name="kernel">CPU でも、GPU と同じカーネルを使う。遅いので、確認だけに使う。</param>
    public SacTrainer(Accelerator accelerator, ILearningWorld world, SacSettings settings, bool kernel = false)
    {
        (this.world, this.settings, worlds, batch) = (world, settings, world.Worlds, settings.Batch);
        int observing = world.Observations, stating = world.States, acting = world.Actions;
        // 覚える場所は、世界の数の倍数。大きな観測でも、記憶が 1 GB ほどに収まるようにする。
        var fits = Math.Min(settings.Memory, (1L << 28) / (observing + stating + acting + 2));
        slots = (int)Math.Max(settings.Ahead + 2, fits / worlds);
        algebra = new(accelerator, kernel);
        policy = new(accelerator, algebra, new(observing, settings.Policy, 2 * acting), settings.Seed, 0.01);
        critics = [.. Enumerable.Range(0, 2).Select(i => new Network<float, Fp32>(accelerator, algebra, new(stating + acting, settings.Critic, 1), settings.Seed + 1 + i))];
        targets = [.. Enumerable.Range(0, 2).Select(i => new Network<float, Fp32>(accelerator, algebra, new(stating + acting, settings.Critic, 1), settings.Seed + 1 + i))];
        policyOptimizer = new(accelerator, algebra, policy, new(MostNorm: 10));
        criticOptimizers = [.. critics.Select(c => new Optimizer<float, Fp32>(accelerator, algebra, c, new(MostNorm: 10)))];
        (policyInputs, criticInputs) = (new(accelerator, algebra, observing, worlds), new(accelerator, algebra, stating, worlds));
        var rows = Math.Max(worlds, batch);
        policyWork = policy.Prepare(rows, true);
        criticWork = [.. critics.Select(c => c.Prepare(batch, true))];
        targetWork = [.. targets.Select(c => c.Prepare(batch, false))];

        ArrayView<TItem> Take<TItem>(long count) where TItem : unmanaged
        {
            var buffer = accelerator.AllocateZeroed<TItem>(count);
            buffer.MemSetToZero();
            buffers.Add(buffer);
            return buffer.View;
        }
        long kept = (long)slots * worlds;
        replay = new()
        {
            Observations = Take<float>(kept * observing), States = Take<float>(kept * stating), Actions = Take<float>(kept * acting),
            Rewards = Take<float>(kept), Ends = Take<int>(kept),
        };
        (observed, stated) = (Take<float>((long)worlds * observing), Take<float>((long)worlds * stating));
        seen = Take<float>((long)rows * (observing + 1));
        (rawObservations, rawStates) = (Take<float>((long)batch * observing), Take<float>((long)batch * stating));
        (observations, nextObservations) = (Take<float>((long)batch * (observing + 1)), Take<float>((long)batch * (observing + 1)));
        (states, nextStates) = (Take<float>((long)batch * (stating + 1)), Take<float>((long)batch * (stating + 1)));
        (inputs, nextInputs) = (Take<float>((long)batch * (stating + acting + 1)), Take<float>((long)batch * (stating + acting + 1)));
        (actions, chances, noise) = (Take<float>((long)rows * acting), Take<float>(batch), Take<float>((long)rows * acting));
        (goals, weights, slopes) = (Take<float>(batch), Take<float>(batch), Take<float>((long)batch * (stating + acting)));
        (picked, parts, sums) = (Take<int>(batch * 3), Take<float>((long)Math.Max(batch, worlds) * 4), Take<float>(4));
        work = Take<float>(Math.Max(Algebra<float, Fp32>.SumSize(batch, 4), Algebra<float, Fp32>.SumSize(worlds, 4)));
        (rate, temperature, record, one) = (Take<float>(1), Take<float>(3), Take<float>(6), Take<float>(1));
        power = Take<float>(2);
        rate.CopyFromCPU([(float)settings.Rate]);
        temperature.CopyFromCPU([(float)Math.Log(settings.Temperature), 0, 0]);
        for (var i = 0; i < 2; i++)
            critics[i].Weights.CopyTo(targets[i].Weights);

        var launcher = algebra.Launcher;
        explore = launcher.Load<uint, uint, int, ArrayView<float>, ArrayView<float>>(ExploreKernel);
        uniform = launcher.Load<uint, uint, int, ArrayView<float>, ArrayView<float>>(UniformKernel);
        squash = launcher.Load<int, ArrayView<float>, ArrayView<float>>(SquashKernel);
        choose = launcher.Load<Pick, ArrayView<int>>(ChooseKernel);
        take = launcher.Load<int, int, ArrayView<int>, ArrayView<float>, ArrayView<float>>(TakeKernel);
        next = launcher.Load<Pick, ReplayViews, ArrayView<int>, ArrayView<float>>(NextKernel);
        join = launcher.Load<int, int, ArrayView<float>, ArrayView<float>, ArrayView<float>>(JoinKernel);
        own = launcher.Load<Pick, ArrayView<int>, ArrayView<float>, ArrayView<float>>(OwnKernel);
        sample = launcher.Load<int, uint, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>>(SampleKernel);
        aim = launcher.Load<Pick, ReplayViews, ArrayView<int>, TargetViews>(AimKernel);
        correct = launcher.Load<float, ReplayViews, ArrayView<int>, TargetViews>(CorrectKernel);
        ones = launcher.Load<ArrayView<float>>(OnesKernel);
        steer = launcher.Load<int, int, float, ArrayView<float>, ActorViews>(SteerKernel);
        follow = launcher.Load<float, ArrayView<float>, ArrayView<float>>(FollowKernel);
        heat = launcher.Load<float, float, int, ArrayView<float>, ArrayView<float>>(HeatKernel);
        measure = launcher.Load<ArrayView<float>, ArrayView<int>, ArrayView<float>>(MeasureKernel);
        fill = launcher.Load<float, ArrayView<float>>(FillKernel);
        gauge = launcher.Load<float, ArrayView<float>, ArrayView<float>>(GaugeKernel);
    }

    public int Round { get; private set; }
    public int Steps => settings.Steps;
    /// <summary>今までに重みを直した回数。</summary>
    public long Updates => updates;

    public void Dispose()
    {
        IDisposable[] parts = [policyWork, .. criticWork, .. targetWork, policyOptimizer, .. criticOptimizers, policyInputs, criticInputs, policy, .. critics, .. targets];
        foreach (var part in parts.Concat(buffers))
            part.Dispose();
    }

    public (float[] Weights, float[] Statistics) Export() => (policy.Weights.GetAsArray(), policyInputs.Statistics.GetAsArray());

    public void Import((float[] Weights, float[] Statistics) from)
    {
        policy.Weights.CopyFromCPU(from.Weights);
        policyInputs.Statistics.CopyFromCPU(from.Statistics);
    }

    public PolicyShape Shape => new(settings.Policy, 2, 0);

    public void Continue((float[] Weights, float[] Statistics) from)
    {
        Import(from);
        // 観測をそろえる値は、学習 10 回分の重みを持たせて引き継ぎ、新しい段階の値へ少しずつ移す。
        policyInputs.Seen = 10.0 * settings.Steps * worlds;
        (held, continued) = (Warmup, true);
    }

    public void Decide(ArrayView<float> observation, ArrayView<float> to, int rows)
    {
        policyInputs.Apply(observation, seen, rows);
        var output = policy.Forward(policyWork, seen, rows);
        squash(rows * world.Actions, world.Actions, output, to);
    }

    public void Learn()
    {
        int observing = world.Observations, stating = world.States, acting = world.Actions;
        fill(6, 0, record);
        for (var t = 0; t < settings.Steps; t++)
        {
            var slot = (int)(written % slots);
            long at = (long)slot * worlds;
            world.Observe(observed, stated);
            policyInputs.Learn(observed, worlds);
            criticInputs.Learn(stated, worlds);
            observed.CopyTo(replay.Observations.SubView(at * observing, (long)worlds * observing));
            stated.CopyTo(replay.States.SubView(at * stating, (long)worlds * stating));
            var action = replay.Actions.SubView(at * acting, (long)worlds * acting);
            // 引き継いだ時は、初めから方策で動かす。
            if (!continued && gathered < settings.Start)
                uniform(worlds * acting, (uint)settings.Seed, moves++, acting, default, action);
            else
            {
                policyInputs.Apply(observed, seen, worlds);
                var output = policy.Forward(policyWork, seen, worlds);
                explore(worlds * acting, (uint)settings.Seed, moves++, acting, output, action);
            }
            var (reward, end) = (replay.Rewards.SubView(at, worlds), replay.Ends.SubView(at, worlds));
            world.Act(action, reward, end);
            measure(worlds * 4, reward, end, parts);
            algebra.Sum(worlds, 4, parts, work, sums);
            gauge(1, 1f / worlds, sums, power);
            follow(3, -1, sums, record.SubView(0, 3));
            written++;
            gathered += worlds;
            // 次の様子まで分かる回が、Ahead 回分たまってから学ぶ。
            if (Math.Min(written, slots) > settings.Ahead && gathered >= Math.Max(settings.Start / 2, batch))
                for (var u = 0; u < settings.Updates; u++)
                    Improve();
        }
        if (held > 0)
            held--;
        Round++;
    }

    public Progress Read()
    {
        var found = record.GetAsArray();
        var samples = (double)settings.Steps * worlds;
        var alpha = Math.Exp(temperature.GetAsArray()[0]);
        // 広がりの平均は、最後に思い出した経験から求める。
        var output = policyWork.Output;
        var acting = world.Actions;
        var spread = output.SubView(0, (long)batch * 2 * acting).GetAsArray().Where((_, i) => i % (2 * acting) >= acting)
            .Average(s => Math.Exp(Math.Clamp(s, leastLog, mostLog)));
        return new(Round, found[0] / samples, found[1] / samples, found[2] / samples, alpha, found[3] / batch, spread, settings.Rate);
    }

    /// <summary>覚えた経験の一部で、評価の網と方策を1回直す。</summary>
    private void Improve()
    {
        int observing = world.Observations, stating = world.States, acting = world.Actions;
        var filled = (int)Math.Min(written, slots);
        var about = new Pick
        {
            Worlds = worlds, Slots = slots, Filled = filled, Oldest = (int)((written - filled) % slots), Ahead = settings.Ahead,
            Observing = observing, Stating = stating, Acting = acting, Seed = Randomness.Mix((uint)settings.Seed, updates, 0x5AC),
            Discount = (float)settings.Discount,
        };
        updates++;
        // 思い出す経験を選ぶ。[0] は始まり、[1] は先の様子、[2] は使った回数（負なら、区切りをまたぐので使わない）。
        choose(batch, about, picked);
        next(batch, about, replay, picked, goals);

        // 目標: 実際の報酬 + 先の様子の、低い方の評価（試す行動の広がりの分を足す）。
        take(batch * observing, observing, batch, picked, replay.Observations, rawObservations);
        take(batch * stating, stating, batch, picked, replay.States, rawStates);
        policyInputs.Apply(rawObservations, nextObservations, batch);
        criticInputs.Apply(rawStates, nextStates, batch);
        var output = policy.Forward(policyWork, nextObservations, batch);
        sample(batch, acting, Randomness.Mix(about.Seed, 1, 1), output, actions, noise, chances);
        join(batch * (stating + acting + 1), stating, acting, nextStates, actions, nextInputs);
        for (var i = 0; i < 2; i++)
            targets[i].Forward(targetWork[i], nextInputs, batch);
        aim(batch, about, replay, picked, new()
        {
            First = targetWork[0].Output, Second = targetWork[1].Output, Chances = chances, Temperature = temperature, Goals = goals, Weights = weights, Power = power,
        });

        // 評価の網を、目標へ近づける。
        own(batch * observing, about with { Stating = observing }, picked, replay.Observations, rawObservations);
        own(batch * stating, about, picked, replay.States, rawStates);
        policyInputs.Apply(rawObservations, observations, batch);
        criticInputs.Apply(rawStates, states, batch);
        own(batch * acting, about with { Stating = acting }, picked, replay.Actions, actions);
        join(batch * (stating + acting + 1), stating, acting, states, actions, inputs);
        for (var i = 0; i < 2; i++)
        {
            critics[i].Forward(criticWork[i], inputs, batch);
            correct(batch, 1f / batch, replay, picked, new() { First = criticWork[i].Output, Goals = goals, Weights = weights, Slopes = criticWork[i].OutputSlope, Lost = parts });
            if (i == 0)
            {
                algebra.Sum(batch, 1, parts, work, sums.SubView(0, 1));
                sums.SubView(0, 1).CopyTo(record.SubView(3, 1));
            }
            critics[i].Backward(criticWork[i], batch);
            criticOptimizers[i].Step(rate);
        }

        if (held == 0)
            ImprovePolicy(about);
        for (var i = 0; i < 2; i++)
            follow((int)targets[i].Weights.Length, (float)settings.Follow, critics[i].Weights, targets[i].Weights);
    }

    private void ImprovePolicy(Pick about)
    {
        int stating = world.States, acting = world.Actions;
        var output = policy.Forward(policyWork, observations, batch);
        sample(batch, acting, Randomness.Mix(about.Seed, 2, 2), output, actions, noise, chances);
        join(batch * (stating + acting + 1), stating, acting, states, actions, inputs);
        for (var i = 0; i < 2; i++)
        {
            critics[i].Forward(criticWork[i], inputs, batch);
            ones(batch, criticWork[i].OutputSlope);
            // 行動で微分した値を求める。重みの勾配は、次の評価の網の直しで上書きする。
            critics[i].Backward(criticWork[i], batch);
        }
        var first = critics[0].InputSlope(criticWork[0], batch);
        var second = critics[1].InputSlope(criticWork[1], batch);
        steer(batch, acting, stating, 1f / batch, temperature, new()
        {
            Output = output, Slopes = policyWork.OutputSlope, Actions = actions, Noise = noise,
            First = criticWork[0].Output, Second = criticWork[1].Output, FirstSlope = first, SecondSlope = second,
        });
        policy.Backward(policyWork, batch);
        policyOptimizer.Step(rate);
        // 試す広がりの強さ: 行動の出にくさが、目標（行動の数の分）に近づくように変える。
        algebra.Sum(batch, 1, chances, work, sums.SubView(0, 1));
        heat(1, (float)settings.Rate, 1f / batch, acting, sums, temperature);
    }

    // ---- カーネル ----

    private static float Spread(float log) => XMath.Exp(XMath.Clamp(log, leastLog, mostLog));

    private static void ExploreKernel(Index1D index, uint seed, uint move, int acting, ArrayView<float> output, ArrayView<float> to)
    {
        int at = index / acting * 2 * acting + index % acting;
        to[index] = Tanh(output[at] + Spread(output[at + acting]) * Randomness.Normal(seed, move, (uint)(int)index));
    }

    private static void UniformKernel(Index1D index, uint seed, uint move, int acting, ArrayView<float> unused, ArrayView<float> to) =>
        to[index] = 2 * Randomness.Uniform(Randomness.Mix(seed, move, (uint)(int)index)) - 1;

    private static void SquashKernel(Index1D index, int acting, ArrayView<float> output, ArrayView<float> to) =>
        to[index] = Tanh(output[index / acting * 2 * acting + index % acting]);

    private static float Tanh(float x)
    {
        var e = XMath.Exp(-2 * XMath.Abs(x));
        var y = (1 - e) / (1 + e);
        return x < 0 ? -y : y;
    }

    /// <summary>次の様子が分かる回の中から、一様に1つ選ぶ。</summary>
    private static void ChooseKernel(Index1D row, Pick p, ArrayView<int> picked)
    {
        var bits = Randomness.Mix(p.Seed, (uint)(int)row, 3);
        var age = (int)(Randomness.Uniform(bits) * (p.Filled - 1));
        var world = (int)(Randomness.Uniform(Randomness.Mix(bits, 1, 4)) * p.Worlds);
        picked[row] = (p.Oldest + age) % p.Slots * p.Worlds + world;
        // ここには、まず古さを置く。
        picked[2 * (picked.IntLength / 3) + row] = age;
    }

    /// <summary>何回先まで使うかを決め、その先の様子の場所と、そこまでの報酬の合計を求める。</summary>
    private static void NextKernel(Index1D row, Pick p, ReplayViews r, ArrayView<int> picked, ArrayView<float> rewards)
    {
        var batch = picked.IntLength / 3;
        int at = picked[row], age = picked[2 * batch + row], world = at % p.Worlds, slot = at / p.Worlds;
        var sum = 0f;
        var factor = 1f;
        var used = 0;
        var ended = false;
        while (used < p.Ahead && age + used < p.Filled - 1)
        {
            var i = (slot + used) % p.Slots * p.Worlds + world;
            var end = r.Ends[i];
            if (end == (int)WorldEnd.TimedOut)
                break;
            sum += factor * r.Rewards[i];
            factor *= p.Discount;
            used++;
            if (end == (int)WorldEnd.Ended)
            {
                ended = true;
                break;
            }
        }
        picked[batch + row] = (slot + used) % p.Slots * p.Worlds + world;
        // 0 回なら、区切りで終わった回なので使わない。終わった時は、先の評価を足さない。
        picked[2 * batch + row] = used == 0 ? -1 : ended ? 0 : used;
        rewards[row] = sum;
    }

    /// <summary>先の様子の行を写す。</summary>
    private static void TakeKernel(Index1D index, int width, int batch, ArrayView<int> picked, ArrayView<float> from, ArrayView<float> to) =>
        to[index] = from[(long)picked[batch + index / width] * width + index % width];

    /// <summary>始まりの様子の行を写す。幅は Stating で渡す。</summary>
    private static void OwnKernel(Index1D index, Pick p, ArrayView<int> picked, ArrayView<float> from, ArrayView<float> to) =>
        to[index] = from[(long)picked[index / p.Stating] * p.Stating + index % p.Stating];

    /// <summary>そろえた状態（最後は 1）の後ろに、行動を入れて、最後に 1 を置く。</summary>
    private static void JoinKernel(Index1D index, int stating, int acting, ArrayView<float> states, ArrayView<float> actions, ArrayView<float> to)
    {
        int width = stating + acting + 1, row = index / width, i = index % width;
        to[index] = i < stating ? states[row * (stating + 1) + i] : i < stating + acting ? actions[row * acting + i - stating] : 1;
    }

    /// <summary>行動を試しに選び、その出やすさの対数も求める。どの行動でも同じ定数も含める。</summary>
    private static void SampleKernel(Index1D row, int acting, uint seed, ArrayView<float> output, ArrayView<float> actions, ArrayView<float> noise, ArrayView<float> chances)
    {
        var sum = 0f;
        for (var i = 0; i < acting; i++)
        {
            int at = row * 2 * acting + i, own = row * acting + i;
            var random = Randomness.Normal(seed, (uint)(int)row, (uint)i);
            var spread = Spread(output[at + acting]);
            var u = output[at] + spread * random;
            var action = Tanh(u);
            (actions[own], noise[own]) = (action, random);
            // 正規分布の出やすさを、tanh で縮めた分だけ直す。log(1 − a²) = 2 (log 2 − u − log(1 + e^(−2u)))。
            var room = 2 * (0.6931472f - XMath.Abs(u) - XMath.Log(1 + XMath.Exp(-2 * XMath.Abs(u))));
            sum += -0.5f * random * random - XMath.Log(spread) - 0.9189385f - room;
        }
        chances[row] = sum;
    }

    private static void AimKernel(Index1D row, Pick p, ReplayViews r, ArrayView<int> picked, TargetViews v)
    {
        var used = picked[2 * (picked.IntLength / 3) + row];
        // 割り引いた合計が 1 ほどの大きさになるように、報酬の大きさをそろえる。
        v.Goals[row] *= (1 - p.Discount) / XMath.Sqrt(v.Power[0] + 1e-8f);
        // カーネルで小数に入れる値は、小数の定数で書く。整数の定数だと、OpenCL への変換で整数のビット列がそのまま小数になる。
        v.Weights[row] = used < 0 ? 0f : 1f;
        // Goals には、ここまでの報酬の合計が入っている。
        if (used <= 0)
            return;
        var factor = 1f;
        for (var i = 0; i < used; i++)
            factor *= p.Discount;
        v.Goals[row] += factor * (XMath.Min(v.First[row], v.Second[row]) - XMath.Exp(v.Temperature[0]) * v.Chances[row]);
    }

    private static void CorrectKernel(Index1D row, float one, ReplayViews r, ArrayView<int> picked, TargetViews v)
    {
        var error = (v.First[row] - v.Goals[row]) * v.Weights[row];
        v.Slopes[row] = error * one;
        v.Lost[row] = error * error;
    }

    private static void OnesKernel(Index1D i, ArrayView<float> to) => to[i] = 1;

    /// <summary>方策の出力（平均と、広がりの対数）で、損失（広がりの強さ × 出やすさの対数 − 評価）を微分する。</summary>
    private static void SteerKernel(Index1D row, int acting, int stating, float one, ArrayView<float> temperature, ActorViews v)
    {
        var alpha = XMath.Exp(temperature[0]);
        var lower = v.First[row] <= v.Second[row];
        for (var i = 0; i < acting; i++)
        {
            var at = row * 2 * acting + i;
            var log = v.Output[at + acting];
            float action = v.Actions[row * acting + i], random = v.Noise[row * acting + i], spread = Spread(log);
            var value = (lower ? v.FirstSlope : v.SecondSlope)[row * (stating + acting) + stating + i];
            var room = 1 - action * action;
            var mean = alpha * 2 * action - value * room;
            var wide = alpha * (2 * action * spread * random - 1) - value * room * spread * random;
            // 端で止めた広がりは、さらに外へは動かさない。
            if (log <= leastLog && wide > 0 || log >= mostLog && wide < 0)
                wide = 0;
            v.Slopes[at] = mean * one;
            v.Slopes[at + acting] = wide * one;
        }
    }

    /// <summary>to を from へ、share の割合だけ近づける。share が負の時は、足す。</summary>
    private static void FollowKernel(Index1D i, float share, ArrayView<float> from, ArrayView<float> to)
    {
        if (share < 0)
            to[i] += from[i];
        else
            to[i] += share * (from[i] - to[i]);
    }

    /// <summary>広がりの強さの対数を、Adam で1回直す。[0] 値、[1] 勾配の平均、[2] 2乗の平均。</summary>
    private static void HeatKernel(Index1D i, float rate, float one, int acting, ArrayView<float> sums, ArrayView<float> temperature)
    {
        // 目標は、出やすさの対数の平均が、行動の数と同じになること。
        var gradient = -(sums[0] * one - acting);
        if (!(gradient - gradient == 0))
            return;
        temperature[1] = 0.9f * temperature[1] + 0.1f * gradient;
        temperature[2] = 0.99f * temperature[2] + 0.01f * gradient * gradient;
        temperature[0] = XMath.Clamp(temperature[0] - rate * temperature[1] / (XMath.Sqrt(temperature[2]) + 1e-8f), -12f, 2f);
    }

    private static void MeasureKernel(Index1D index, ArrayView<float> rewards, ArrayView<int> ends, ArrayView<float> to)
    {
        int i = index / 4, kind = index % 4;
        to[index] = kind == 0 ? rewards[i] : kind == 3 ? rewards[i] * rewards[i] : ends[i] == kind ? 1f : 0f;
    }

    /// <summary>報酬の2乗の、最近の平均。[0] 平均、[1] 足した回数。</summary>
    private static void GaugeKernel(Index1D i, float one, ArrayView<float> sums, ArrayView<float> power)
    {
        var next = sums[3] * one;
        if (!(next - next == 0))
            return;
        power[1] += 1;
        // 初めは全部の平均。その後は、古い値を少しずつ忘れる。
        power[0] += (next - power[0]) * XMath.Max(1 / power[1], 0.02f);
    }

    private static void FillKernel(Index1D i, float value, ArrayView<float> to) => to[i] = value;
}

/// <summary>覚えた経験。[回][世界][項目] の順。古いものから上書きする。</summary>
public struct ReplayViews
{
    public ArrayView<float> Observations, States, Actions, Rewards;
    public ArrayView<int> Ends;
}

/// <summary>経験の選び方。</summary>
public struct Pick
{
    public int Worlds, Slots, Filled, Oldest, Ahead, Observing, Stating, Acting;
    public uint Seed;
    public float Discount;
}

public struct TargetViews
{
    public ArrayView<float> First, Second, Chances, Temperature, Goals, Weights, Slopes, Lost, Power;
}

public struct ActorViews
{
    public ArrayView<float> Output, Slopes, Actions, Noise, First, Second, FirstSlope, SecondSlope;
}
