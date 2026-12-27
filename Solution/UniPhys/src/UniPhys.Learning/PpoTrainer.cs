using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Physics;

namespace UniPhys.Learning;

/// <summary>学び方の決まり。</summary>
/// <param name="Steps">1回の学習の前に、世界ごとに何回判断して経験を集めるか。</param>
/// <param name="Rounds">集めた経験を、何周使うか。</param>
/// <param name="Batches">1周を、いくつに分けて学ぶか。</param>
/// <param name="Discount">1回先の報酬を、今の何倍とみなすか。</param>
/// <param name="Trace">先の報酬を、評価の網に頼らずに、実際の報酬からどれだけ見るか（GAE の λ）。</param>
/// <param name="Clip">1回の学習で、行動の出やすさを変えてよい割合。</param>
/// <param name="Entropy">いろいろな行動を試し続けさせる強さ。</param>
/// <param name="Change">1回の学習で、方策が変わる量（KL）の目標。学習率を、これに合わせて変える。</param>
/// <param name="Spread">初めに試す行動の広がり。</param>
public sealed record PpoSettings(int Steps = 24, int Rounds = 5, int Batches = 4, double Discount = 0.99, double Trace = 0.95, double Clip = 0.2,
    double Entropy = 0.005, double Rate = 1e-3, double Change = 0.01, double Spread = 1, int Seed = 1)
{
    public IReadOnlyList<int> Policy { get; init; } = [512, 256, 128];
    public IReadOnlyList<int> Critic { get; init; } = [512, 256, 128];
}

/// <summary>学習の1回分の記録。</summary>
/// <param name="Reward">1回の判断で得た報酬の平均。</param>
/// <param name="Ended">1回の判断で、失敗か成功で終わった世界の割合。</param>
/// <param name="Lost">評価の網の、誤差の2乗の平均。</param>
public readonly record struct Progress(int Round, double Reward, double Ended, double TimedOut, double Change, double Lost, double Spread, double Rate);

/// <summary>行動の出やすさから勾配を求めるための係数。</summary>
public struct PpoRates
{
    public int Actions;
    public float Clip, Entropy, One;
}

/// <summary>たくさんの世界で試しながら、方策を少しずつ良くする（PPO。Schulman ほか、2017）。</summary>
/// <remarks>経験も網も、デバイスのメモリに置いたままにする。CPU へ写すのは Read の時だけ。1つのスレッドから使う。</remarks>
public sealed class PpoTrainer : ITrainer
{
    private readonly ILearningWorld world;
    private readonly PpoSettings settings;
    private readonly Algebra<float, Fp32> algebra;
    private readonly Network<float, Fp32> policy, critic;
    private readonly Optimizer<float, Fp32> policyOptimizer, criticOptimizer;
    private readonly Normalizer policyInputs, criticInputs;
    private readonly Network<float, Fp32>.Workspace policyWork, criticWork;
    private readonly List<MemoryBuffer> buffers = [];
    private readonly ArrayView<float> observed, stated, observations, states, actions, chances, means, oldSpread, rewards, values, targets, gains;
    private readonly ArrayView<float> pickedObservations, pickedStates, spreadSlopes, changes, rate, work, moments, momentSums, record, lost;
    private readonly ArrayView<int> ends;
    private readonly int batch, worlds, samples, half;
    private readonly Action<Index1D, uint, uint, int, ArrayView<float>, ArrayView<float>, ArrayView<float>> choose;
    private readonly Action<Index1D, int, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>> weigh;
    private readonly Action<Index1D, float, ArrayView<float>, ArrayView<float>, ArrayView<int>> extend;
    private readonly Action<Index1D, int, int, float, float, ArrayView<float>, ArrayView<float>, ArrayView<int>, ArrayView<float>, ArrayView<float>> look;
    private readonly Action<Index1D, ArrayView<float>, ArrayView<int>, ArrayView<float>> measure;
    private readonly Action<Index1D, ArrayView<float>, ArrayView<float>> square;
    private readonly Action<Index1D, float, ArrayView<float>, ArrayView<float>> level;
    private readonly Action<Index1D, int, int, int, int, uint, ArrayView<float>, ArrayView<float>> pick;
    private readonly Action<Index1D, PpoRates, int, int, int, uint, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>, PpoViews> improve;
    private readonly Action<Index1D, int, int, int, float, uint, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>> correct;
    private readonly Action<Index1D, float, ArrayView<float>, ArrayView<float>> adapt;
    private int moves;

    /// <param name="kernel">CPU でも、GPU と同じカーネルを使う。遅いので、確認だけに使う。</param>
    public PpoTrainer(Accelerator accelerator, ILearningWorld world, PpoSettings settings, bool kernel = false)
    {
        (this.world, this.settings) = (world, settings);
        (worlds, samples) = (world.Worlds, world.Worlds * settings.Steps);
        batch = samples / settings.Batches;
        if (batch < 1)
            throw new ArgumentException("経験の数より多くには分けられない", nameof(settings));
        half = Randomness.HalfBits(samples);
        int observing = world.Observations, stating = world.States, acting = world.Actions;
        algebra = new(accelerator, kernel);
        policy = new(accelerator, algebra, new(observing, settings.Policy, acting, Extra: acting), settings.Seed, 0.01);
        critic = new(accelerator, algebra, new(stating, settings.Critic, 1), settings.Seed + 1);
        policy.Weights.SubView(policy.ExtraAt, acting).CopyFromCPU(Enumerable.Repeat((float)Math.Log(settings.Spread), acting).ToArray());
        (policyOptimizer, criticOptimizer) = (new(accelerator, algebra, policy, new()), new(accelerator, algebra, critic, new()));
        (policyInputs, criticInputs) = (new(accelerator, algebra, observing, worlds), new(accelerator, algebra, stating, worlds));
        (policyWork, criticWork) = (policy.Prepare(Math.Max(worlds, batch), true), critic.Prepare(Math.Max(worlds, batch), true));

        ArrayView<TItem> Take<TItem>(long count) where TItem : unmanaged
        {
            var buffer = accelerator.Allocate1D<TItem>(count);
            buffer.MemSetToZero();
            buffers.Add(buffer);
            return buffer.View;
        }
        (observed, stated) = (Take<float>((long)worlds * observing), Take<float>((long)worlds * stating));
        (observations, states) = (Take<float>((long)samples * (observing + 1)), Take<float>((long)(samples + worlds) * (stating + 1)));
        (actions, means, chances, oldSpread) = (Take<float>((long)samples * acting), Take<float>((long)samples * acting), Take<float>(samples), Take<float>(acting));
        (rewards, ends, values, targets, gains) = (Take<float>(samples), Take<int>(samples), Take<float>(samples + worlds), Take<float>(samples), Take<float>(samples));
        (pickedObservations, pickedStates) = (Take<float>((long)batch * (observing + 1)), Take<float>((long)batch * (stating + 1)));
        (spreadSlopes, changes, lost) = (Take<float>((long)batch * acting), Take<float>(batch), Take<float>(batch));
        (rate, record, moments, momentSums) = (Take<float>(1), Take<float>(6), Take<float>((long)samples * 3), Take<float>(3));
        work = Take<float>(Math.Max(Algebra<float, Fp32>.SumSize(samples, 3), Algebra<float, Fp32>.SumSize(batch, acting)));
        rate.CopyFromCPU([(float)settings.Rate]);

        choose = algebra.Launcher.Load<uint, uint, int, ArrayView<float>, ArrayView<float>, ArrayView<float>>(ChooseKernel);
        weigh = algebra.Launcher.Load<int, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>>(WeighKernel);
        extend = algebra.Launcher.Load<float, ArrayView<float>, ArrayView<float>, ArrayView<int>>(ExtendKernel);
        look = algebra.Launcher.Load<int, int, float, float, ArrayView<float>, ArrayView<float>, ArrayView<int>, ArrayView<float>, ArrayView<float>>(LookKernel);
        measure = algebra.Launcher.Load<ArrayView<float>, ArrayView<int>, ArrayView<float>>(MeasureKernel);
        square = algebra.Launcher.Load<ArrayView<float>, ArrayView<float>>(SquareKernel);
        level = algebra.Launcher.Load<float, ArrayView<float>, ArrayView<float>>(LevelKernel);
        pick = algebra.Launcher.Load<int, int, int, int, uint, ArrayView<float>, ArrayView<float>>(PickKernel);
        improve = algebra.Launcher.Load<PpoRates, int, int, int, uint, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>, PpoViews>(ImproveKernel);
        correct = algebra.Launcher.Load<int, int, int, float, uint, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>>(CorrectKernel);
        adapt = algebra.Launcher.Load<float, ArrayView<float>, ArrayView<float>>(AdaptKernel);
    }

    /// <summary>方策の網の、初めの層の幅。</summary>
    public int FirstWidth => settings.Policy.Count > 0 ? settings.Policy[0] : world.Actions;

    /// <summary>今までに学習した回数。</summary>
    public int Round { get; private set; }
    public int Steps => settings.Steps;

    public void Dispose()
    {
        foreach (var part in new IDisposable[] { policyWork, criticWork, policyOptimizer, criticOptimizer, policyInputs, criticInputs, policy, critic }.Concat(buffers))
            part.Dispose();
    }

    /// <summary>経験を集めて、1回学習する。</summary>
    public void Learn()
    {
        Collect();
        Prepare();
        var acting = world.Actions;
        policy.Weights.SubView(policy.ExtraAt, acting).CopyTo(oldSpread);
        for (var round = 0; round < settings.Rounds; round++)
        {
            var seed = Randomness.Mix((uint)settings.Seed, (uint)Round, (uint)round);
            for (var part = 0; part < settings.Batches; part++)
                Improve(part * batch, seed);
        }
        Round++;
    }

    /// <summary>方策の重みと、観測をそろえる値の写し。</summary>
    public (float[] Weights, float[] Statistics) Export() => (policy.Weights.GetAsArray(), policyInputs.Statistics.GetAsArray());

    /// <summary>同じ形の方策の写しを受け取る。</summary>
    public void Import((float[] Weights, float[] Statistics) from)
    {
        policy.Weights.CopyFromCPU(from.Weights);
        policyInputs.Statistics.CopyFromCPU(from.Statistics);
    }

    /// <summary>引き継いだ後、試す行動の広がりの下限。前の段階で狭くなりすぎると、新しい動きが出ない。</summary>
    private const double leastSpread = 0.5;
    /// <summary>引き継いだ後、方策を変えずに、評価の網だけを学ぶ回数。</summary>
    public const int Warmup = 5;
    private int held;

    /// <summary>
    /// 前に学んだ方策から学習を続ける。経験を集める前に呼ぶ。報酬は前と違ってよい。評価の網は引き継がず作り直すので、
    /// 初めの <see cref="Warmup"/> 回は方策を変えずに、評価の網を今の報酬に合わせる。
    /// </summary>
    public void Continue((float[] Weights, float[] Statistics) from)
    {
        Import(from);
        var spread = policy.Weights.SubView(policy.ExtraAt, world.Actions);
        spread.CopyFromCPU([.. spread.GetAsArray().Select(s => Math.Max(s, (float)Math.Log(leastSpread)))]);
        // 観測をそろえる値は、学習 10 回分の重みを持たせて引き継ぎ、新しい段階の値へ少しずつ移す。
        policyInputs.Seen = 10.0 * samples;
        held = Warmup;
    }

    /// <summary>試す動きを付けずに、今の方策の行動を求める。</summary>
    /// <param name="rows">世界の数。集める時の世界の数まで。</param>
    public void Decide(ArrayView<float> observation, ArrayView<float> to, int rows)
    {
        // observations の初めの世界の分は、次に経験を集める時に上書きされるので、借りてよい。
        policyInputs.Apply(observation, observations, rows);
        policy.Forward(policyWork, observations, rows).SubView(0, (long)rows * world.Actions).CopyTo(to);
    }

    /// <summary>最後の学習の記録を CPU へ写す。デバイスの計算が終わるのを待つ。</summary>
    public Progress Read()
    {
        var found = record.GetAsArray();
        var spread = policy.Weights.SubView(policy.ExtraAt, world.Actions).GetAsArray();
        return new(Round, found[0] / samples, found[1] / samples, found[2] / samples, found[3] / batch, found[4] / batch, spread.Average(s => Math.Exp(s)), rate.GetAsArray()[0]);
    }

    private void Collect()
    {
        int observing = world.Observations, stating = world.States, acting = world.Actions;
        var spread = policy.Weights.SubView(policy.ExtraAt, acting);
        for (var t = 0; t <= settings.Steps; t++)
        {
            var at = t * worlds;
            world.Observe(observed, stated);
            var state = states.SubView((long)at * (stating + 1), (long)worlds * (stating + 1));
            criticInputs.Learn(stated, worlds);
            criticInputs.Apply(stated, state, worlds);
            critic.Forward(criticWork, state, worlds).SubView(0, worlds).CopyTo(values.SubView(at, worlds));
            if (t == settings.Steps)
                break;
            var observation = observations.SubView((long)at * (observing + 1), (long)worlds * (observing + 1));
            policyInputs.Learn(observed, worlds);
            policyInputs.Apply(observed, observation, worlds);
            ArrayView<float> mean = means.SubView((long)at * acting, (long)worlds * acting), action = actions.SubView((long)at * acting, (long)worlds * acting);
            policy.Forward(policyWork, observation, worlds).SubView(0, (long)worlds * acting).CopyTo(mean);
            choose(worlds * acting, (uint)settings.Seed, (uint)moves++, acting, mean, spread, action);
            weigh(worlds, acting, mean, spread, action, chances.SubView(at, worlds));
            var (reward, end) = (rewards.SubView(at, worlds), ends.SubView(at, worlds));
            world.Act(action, reward, end);
        }
    }

    /// <summary>経験ごとに、予想よりどれだけ良かったかを求める。</summary>
    private void Prepare()
    {
        measure(samples * 3, rewards, ends, moments);
        algebra.Sum(samples, 3, moments, work, momentSums);
        momentSums.CopyTo(record.SubView(0, 3));
        extend(samples, (float)settings.Discount, rewards, values, ends);
        look(worlds, worlds, settings.Steps, (float)settings.Discount, (float)(settings.Discount * settings.Trace), rewards, values, ends, gains, targets);
        // 良し悪しの平均を 0、広がりを 1 にそろえる。
        for (var pass = 0; pass < 2; pass++)
        {
            var own = moments.SubView(0, samples);
            if (pass == 0)
                gains.CopyTo(own);
            else
                square(samples, gains, own);
            algebra.Sum(samples, 1, own, work, momentSums.SubView(pass, 1));
        }
        level(samples, 1f / samples, momentSums, gains);
    }

    private void Improve(int start, uint seed)
    {
        int observing = world.Observations, stating = world.States, acting = world.Actions;
        pick(batch * (observing + 1), observing + 1, start, samples, half, seed, observations, pickedObservations);
        pick(batch * (stating + 1), stating + 1, start, samples, half, seed, states, pickedStates);
        if (Round >= held)
            ImprovePolicy(start, seed);

        critic.Forward(criticWork, pickedStates, batch);
        correct(batch, start, samples, half, 1f / batch, seed, targets, criticWork.Output, criticWork.OutputSlope, lost);
        algebra.Sum(batch, 1, lost, work, record.SubView(4, 1));
        critic.Backward(criticWork, batch);
        criticOptimizer.Step(rate);
    }

    private void ImprovePolicy(int start, uint seed)
    {
        var acting = world.Actions;
        policy.Forward(policyWork, pickedObservations, batch);
        var spread = policy.Weights.SubView(policy.ExtraAt, acting);
        var rates = new PpoRates { Actions = acting, Clip = (float)settings.Clip, Entropy = (float)settings.Entropy, One = 1f / batch };
        improve(batch, rates, start, samples, half, seed, policyWork.Output, spread, policyWork.OutputSlope, spreadSlopes,
            new() { Actions = actions, Means = means, Spread = oldSpread, Chances = chances, Gains = gains, Changes = changes });
        // 学習率は、重みを直す前に、今の変わり方に合わせる。
        algebra.Sum(batch, 1, changes, work, record.SubView(3, 1));
        adapt(1, (float)(settings.Change * batch), record.SubView(3, 1), rate);
        policy.Backward(policyWork, batch);
        algebra.Sum(batch, acting, spreadSlopes, work, policy.Gradients.SubView(policy.ExtraAt, acting));
        policyOptimizer.Step(rate);
    }

    // ---- カーネル ----

    /// <summary>平均のまわりで、行動を試しに散らす。</summary>
    private static void ChooseKernel(Index1D index, uint seed, uint move, int width, ArrayView<float> mean, ArrayView<float> spread, ArrayView<float> to) =>
        to[index] = mean[index] + XMath.Exp(spread[index % width]) * Randomness.Normal(seed, move, (uint)(int)index);

    /// <summary>選んだ行動の出やすさの対数。どの行動でも同じ定数は省く。</summary>
    private static float Chance(int width, int at, int from, ArrayView<float> mean, ArrayView<float> spread, ArrayView<float> action)
    {
        var sum = 0f;
        for (var i = 0; i < width; i++)
        {
            var off = (action[from + i] - mean[at + i]) * XMath.Exp(-spread[i]);
            sum -= 0.5f * off * off + spread[i];
        }
        return sum;
    }

    private static void WeighKernel(Index1D row, int width, ArrayView<float> mean, ArrayView<float> spread, ArrayView<float> action, ArrayView<float> to) =>
        to[row] = Chance(width, row * width, row * width, mean, spread, action);

    /// <summary>時間の区切りで終わった時は、続けていれば得られた報酬を、評価の網の予想で足す。</summary>
    private static void ExtendKernel(Index1D i, float discount, ArrayView<float> rewards, ArrayView<float> values, ArrayView<int> ends)
    {
        if (ends[i] == (int)WorldEnd.TimedOut)
            rewards[i] += discount * values[i];
    }

    /// <summary>世界ごとに、後ろから順に、予想との差を集める（GAE）。</summary>
    private static void LookKernel(Index1D world, int worlds, int steps, float discount, float trace, ArrayView<float> rewards, ArrayView<float> values, ArrayView<int> ends, ArrayView<float> gains, ArrayView<float> targets)
    {
        var gain = 0f;
        for (var t = steps - 1; t >= 0; t--)
        {
            var i = t * worlds + world;
            var goes = ends[i] == 0 ? 1f : 0f;
            gain = rewards[i] + goes * discount * values[i + worlds] - values[i] + goes * trace * gain;
            gains[i] = gain;
            targets[i] = gain + values[i];
        }
    }

    private static void MeasureKernel(Index1D index, ArrayView<float> rewards, ArrayView<int> ends, ArrayView<float> to)
    {
        int i = index / 3, kind = index % 3;
        to[index] = kind == 0 ? rewards[i] : ends[i] == kind ? 1 : 0;
    }

    private static void SquareKernel(Index1D i, ArrayView<float> from, ArrayView<float> to) => to[i] = from[i] * from[i];

    private static void LevelKernel(Index1D i, float one, ArrayView<float> sums, ArrayView<float> gains)
    {
        var mean = sums[0] * one;
        gains[i] = (gains[i] - mean) / XMath.Sqrt(XMath.Max(0f, sums[1] * one - mean * mean) + 1e-8f);
    }

    /// <summary>混ぜた順に、行を写す。</summary>
    private static void PickKernel(Index1D index, int width, int start, int count, int half, uint seed, ArrayView<float> from, ArrayView<float> to) =>
        to[index] = from[Randomness.Shuffled(start + index / width, count, half, seed) * width + index % width];

    private static void ImproveKernel(Index1D row, PpoRates r, int start, int count, int half, uint seed, ArrayView<float> mean, ArrayView<float> spread, ArrayView<float> slopes, ArrayView<float> spreadSlopes, PpoViews old)
    {
        var from = Randomness.Shuffled(start + row, count, half, seed);
        var ratio = XMath.Exp(Chance(r.Actions, row * r.Actions, from * r.Actions, mean, spread, old.Actions) - old.Chances[from]);
        var gain = old.Gains[from];
        // 変えすぎた方へは、それ以上進めない。
        var free = gain >= 0 ? ratio < 1 + r.Clip : ratio > 1 - r.Clip;
        var push = free ? -gain * ratio * r.One : 0;
        var change = 0f;
        for (var i = 0; i < r.Actions; i++)
        {
            int own = row * r.Actions + i, other = from * r.Actions + i;
            float narrow = XMath.Exp(-spread[i]), off = (old.Actions[other] - mean[own]) * narrow;
            slopes[own] = push * off * narrow;
            spreadSlopes[own] = push * (off * off - 1) - r.Entropy * r.One;
            float shift = (old.Means[other] - mean[own]) * narrow, wide = XMath.Exp(old.Spread[i] - spread[i]);
            change += spread[i] - old.Spread[i] + 0.5f * (wide * wide + shift * shift) - 0.5f;
        }
        old.Changes[row] = change;
    }

    private static void CorrectKernel(Index1D row, int start, int count, int half, float one, uint seed, ArrayView<float> targets, ArrayView<float> values, ArrayView<float> slopes, ArrayView<float> lost)
    {
        var error = values[row] - targets[Randomness.Shuffled(start + row, count, half, seed)];
        slopes[row] = error * one;
        lost[row] = error * error;
    }

    private static void AdaptKernel(Index1D i, float goal, ArrayView<float> change, ArrayView<float> rate)
    {
        if (change[0] > 2 * goal)
            rate[0] = XMath.Max(1e-5f, rate[0] / 1.5f);
        else if (change[0] < goal / 2)
            rate[0] = XMath.Min(1e-2f, rate[0] * 1.5f);
    }
}

/// <summary>経験を集めた時の記録。1つのカーネルに渡せる引数の数に限りがあるので、まとめる。</summary>
public struct PpoViews
{
    public ArrayView<float> Actions, Means, Spread, Chances, Gains, Changes;
}
