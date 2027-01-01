using UniPhys.Compute;
using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Learning;

/// <summary>
/// 学習設定のばらつきを、観測と行動の通り道にかける。値は（乱数の種、ばらつきの番号、世界、試しの番号）から毎回計算するので、
/// 同じ学習設定からは同じ値が出る。
/// </summary>
internal sealed class Disturbance : IDisposable
{
    /// <summary>欠けが続いた時に、さかのぼって前の値を探す回数。</summary>
    private const int Lookback = 8;

    private enum Kind { SensorNoise, SensorBias, SensorDelay, SensorStep, SensorLoss, ActionNoise, ActionDelay, ActionStep, ActionLoss, MotorLag, MotorStrength, BodyMass, BodyFriction, JointFriction, MotorSpeed }

    /// <param name="Target">観測では、まとまりの番号（0 はすべて）。行動では、行動の番号（-1 はすべて）。</param>
    public struct Rule
    {
        public int Kind, Number, Target, Spread;
        public float Low, High, Least, Most;
    }

    public struct Shape
    {
        public int Worlds, Channels, Stride, Slots, Every, Tick;
        public uint Seed;
        public float Step, TickTime, Reserve;
    }

    private readonly List<MemoryBuffer> buffers = [];
    private readonly ArrayView<Rule> sensorRules, actionRules;
    private readonly ArrayView<float> seen, sent, lagged, delivered, effective, strength, loaded;
    private readonly Action<Index1D, Shape, ArrayView<Rule>, ArrayView<int>, ArrayView<float>, ArrayView<float>, ArrayView<float>> sense = null!;
    private readonly Action<Index1D, Shape, ArrayView<int>, ArrayView<float>, ArrayView<float>> remember = null!;
    private readonly Action<Index1D, Shape, ArrayView<Rule>, ArrayView<int>, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>> send = null!;
    private readonly Action<Index1D, int, float, ArrayView<float>, ArrayView<JointGoal>, ArrayView<int>> weaken = null!;
    private readonly ArrayView<int> driven;
    private readonly ArrayView<Rule> bodyRules;
    private readonly ArrayView<float> properties;
    private readonly Action<Index1D, Shape, ArrayView<Rule>, ArrayView<int>, ArrayView<int>, ArrayView<float>> redraw = null!;
    private readonly ArrayView<int> fields;
    private readonly Action<ArrayView<int>, ArrayView<float>>? apply;
    private Shape shape, acting;

    /// <summary>モーターの強さの倍率の上限。モーターに伝える上限のトルクと力は、この倍にしておく。</summary>
    public float Reserve { get; } = 1;

    /// <summary>モーターに伝える上限に掛けておく倍率。</summary>
    public static float ReserveOf(IReadOnlyList<Variation> variations) => variations.Where(v => v.Quantity == VariedQuantities.MotorStrength)
        .Select(v => (float)Math.Min(10, v.Spread == Spread.Normal ? v.Low + 4 * v.High : v.High)).DefaultIfEmpty(1).Max() is var most && most > 1 ? most : 1;
    public bool Senses => sensorRules.Length > 0;
    public bool Acts => actionRules.Length > 0;
    /// <summary>雑音などを加えた観測。[世界][値]。</summary>
    public ArrayView<float> Seen => delivered;
    /// <summary>モーターに届く行動。[世界][行動]。</summary>
    public ArrayView<float> Sent => effective;
    /// <summary>物を押す力に使う行動。モーターの強さを掛け、倍率の上限で割ってある。</summary>
    public ArrayView<float> Loaded => loaded;

    /// <param name="places">物と関節の性質のばらつきがかかる所。</param>
    /// <param name="scaler">places の順の値を、印の付いた世界に入れる。</param>
    /// <param name="actionNames">行動の呼び名。番号の順。</param>
    /// <param name="moves">関節を動かす行動の、行動の番号。</param>
    /// <exception cref="UserCodeException">値が正しくないか、指定した対象が無い。</exception>
    public Disturbance(Accelerator accelerator, IReadOnlyList<Variation> variations, int seed, int worlds, int observations, int stride, IReadOnlyList<string> actionNames,
        IReadOnlyList<int> moves, int every, double tick,
        Func<Variation, IReadOnlyList<(Guid? Body, Guid? Joint, ScaledProperty Property)>> places,
        Func<IReadOnlyList<(Guid? Body, Guid? Joint, ScaledProperty Property)>, Action<ArrayView<int>, ArrayView<float>>> scaler)
    {
        var (bodies, slots) = (new List<Rule>(), new List<(Guid? Body, Guid? Joint, ScaledProperty Property)>());
        var (sensors, actions) = (new List<Rule>(), new List<Rule>());
        double sensorDelay = 0, actionDelay = 0;
        Reserve = ReserveOf(variations);
        foreach (var (number, v) in variations.Index())
        {
            if (v.Problem() is { } wrong)
                throw new UserCodeException(wrong.Ja);
            var q = VariedQuantities.Find(v.Quantity)!;
            var rule = new Rule
            {
                Kind = (int)Enum.Parse<Kind>(v.Quantity, true), Number = number, Spread = (int)v.Spread, Low = (float)v.Low, High = (float)v.High, Least = (float)q.Least, Most = (float)q.Most,
            };
            if (q.Part == VariedPart.Body)
            {
                foreach (var place in places(v))
                {
                    if (!slots.Contains(place))
                        slots.Add(place);
                    bodies.Add(rule with { Target = slots.IndexOf(place) });
                }
                continue;
            }
            var largest = (float)Math.Min(q.Most, v.Spread == Spread.Normal ? v.Low + 4 * v.High : v.High);
            if (q.Part == VariedPart.Sensor)
            {
                if (v.Quantity == VariedQuantities.SensorDelay)
                    sensorDelay += largest;
                rule.Target = UserCode.GroupKey(v.Target);
                sensors.Add(rule);
                continue;
            }
            if (v.Quantity == VariedQuantities.ActionDelay)
                actionDelay += largest;
            if (v.Target.Length == 0)
            {
                actions.Add(rule with { Target = -1 });
                continue;
            }
            var found = actionNames.Index().Where(a => a.Item == v.Target || a.Item.Split('|')[0] == v.Target).Select(a => a.Index).ToList();
            if (found.Count == 0)
                throw new UserCodeException($"ばらつきの対象「{v.Target}」という行動がありません。あるのは: {string.Join("、", actionNames)}");
            actions.AddRange(found.Select(a => rule with { Target = a }));
        }

        ArrayView<T> Take<T>(long count) where T : unmanaged
        {
            var buffer = accelerator.AllocateZeroed<T>(Math.Max(1, count));
            buffer.MemSetToZero();
            buffers.Add(buffer);
            return buffer.View.SubView(0, count);
        }
        sensorRules = Take<Rule>(sensors.Count);
        if (sensors.Count > 0)
            sensorRules.CopyFromCPU(sensors.ToArray());
        actionRules = Take<Rule>(actions.Count);
        if (actions.Count > 0)
            actionRules.CopyFromCPU(actions.ToArray());

        var step = every * tick;
        shape = new() { Worlds = worlds, Channels = observations, Stride = stride, Every = every, Seed = Randomness.Mix((uint)seed, 0xD157, 1), Step = (float)step, TickTime = (float)tick };
        shape.Slots = (int)Math.Round(sensorDelay / step) + Lookback + 1;
        acting = shape with { Channels = actionNames.Count, Stride = actionNames.Count, Slots = (int)Math.Ceiling(actionDelay / step) + Lookback + 2 };

        var launcher = new Launcher(accelerator, false);
        if (bodies.Count > 0)
        {
            bodyRules = Take<Rule>(bodies.Count);
            bodyRules.CopyFromCPU(bodies.ToArray());
            properties = Take<float>((long)worlds * slots.Count);
            fields = Take<int>(slots.Count);
            fields.CopyFromCPU(slots.Select(s => (int)s.Property).ToArray());
            redraw = launcher.Load<Shape, ArrayView<Rule>, ArrayView<int>, ArrayView<int>, ArrayView<float>>(RedrawKernel);
            apply = scaler(slots);
        }
        if (sensors.Count > 0)
        {
            seen = Take<float>((long)worlds * shape.Slots * observations);
            delivered = Take<float>((long)worlds * observations);
            sense = launcher.Load<Shape, ArrayView<Rule>, ArrayView<int>, ArrayView<float>, ArrayView<float>, ArrayView<float>>(SenseKernel);
        }
        if (actions.Count > 0)
        {
            sent = Take<float>((long)worlds * acting.Slots * acting.Channels);
            lagged = Take<float>((long)worlds * acting.Channels);
            effective = Take<float>((long)worlds * acting.Channels);
            strength = Take<float>((long)worlds * acting.Channels);
            loaded = Take<float>((long)worlds * acting.Channels);
            acting.Reserve = Reserve;
            driven = Take<int>(moves.Count);
            if (moves.Count > 0)
                driven.CopyFromCPU(moves.ToArray());
            remember = launcher.Load<Shape, ArrayView<int>, ArrayView<float>, ArrayView<float>>(RememberKernel);
            send = launcher.Load<Shape, ArrayView<Rule>, ArrayView<int>, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>>(SendKernel);
            weaken = launcher.Load<int, float, ArrayView<float>, ArrayView<JointGoal>, ArrayView<int>>(WeakenKernel);
        }
    }

    public void Dispose()
    {
        foreach (var buffer in buffers)
            buffer.Dispose();
    }

    /// <summary>新しい試しを始めた世界（marked）の、物と関節の性質を引き直す。</summary>
    public void Redraw(ArrayView<int> marked, ArrayView<int> ages)
    {
        if (apply is null)
            return;
        redraw(shape.Worlds * (int)fields.Length, shape, bodyRules, fields, ages, properties);
        apply(marked, properties);
    }

    /// <summary>今の観測 observed から、方策が受け取る値を作る。同じ判断の中で何度呼んでも、同じ値になる。</summary>
    public void Sense(ArrayView<float> observed, ArrayView<int> ages) => sense(shape.Worlds * shape.Channels, shape, sensorRules, ages, observed, seen, delivered);

    /// <summary>方策が選んだ行動を覚える。判断のたびに1回呼ぶ。</summary>
    public void Remember(ArrayView<float> actions, ArrayView<int> ages) => remember(acting.Worlds * acting.Channels, acting, ages, actions, sent);

    /// <summary>判断の間隔の tick 番目の物理のステップで、届いている行動を Sent に書く。</summary>
    public void Send(int tick, ArrayView<int> ages)
    {
        var now = acting;
        now.Tick = tick;
        send(now.Worlds * now.Channels, now, actionRules, ages, sent, lagged, effective, strength, loaded);
    }

    /// <summary>関節への指示の上限に、この世界のモーターの強さを掛ける。</summary>
    public void Weaken(ArrayView<JointGoal> goals)
    {
        if (driven.Length > 0)
            weaken(acting.Worlds * (int)driven.Length, acting.Channels, Reserve, strength, goals, driven);
    }

    // ---- カーネル ----

    /// <summary>ばらつき1つの、この世界のこの試しでの値。</summary>
    private static float Drawn(Rule r, uint seed, int world, int trial)
    {
        var key = Randomness.Mix(Randomness.Mix(seed, (uint)r.Number, 3), (uint)world, (uint)trial);
        float value;
        if (r.Spread == (int)Core.Spread.Normal)
            value = r.Low + r.High * Randomness.Normal(key, 11, 5);
        else
        {
            var at = Randomness.Uniform(Randomness.Mix(key, 7, 2));
            value = r.Spread == (int)Core.Spread.LogUniform ? XMath.Exp(XMath.Log(r.Low) + at * (XMath.Log(r.High) - XMath.Log(r.Low))) : r.Low + at * (r.High - r.Low);
        }
        return XMath.Clamp(value, r.Least, r.Most);
    }

    /// <summary>世界、試し、値の番号、何回目の値かで決まる、この回だけの乱数の種。</summary>
    private static uint Sample(uint seed, int number, int world, int trial, int channel, int age) =>
        Randomness.Mix(Randomness.Mix(seed, (uint)number, 9), Randomness.Mix((uint)world, (uint)trial, (uint)channel), (uint)age);

    /// <summary>欠けを数えて、実際に届いている値が何回目のものかを返す。初めから一度も届いていなければ -1。</summary>
    private static int Arrived(int age, float loss, uint seed, int world, int trial, int channel)
    {
        for (var back = 0; back <= Lookback; back++)
        {
            if (age - back < 0)
                return -1;
            if (loss <= 0 || Randomness.Uniform(Sample(seed, 1000, world, trial, channel, age - back)) >= loss)
                return age - back;
        }
        return XMath.Max(age - Lookback, 0);
    }

    private static void SenseKernel(Index1D index, Shape s, ArrayView<Rule> rules, ArrayView<int> ages, ArrayView<float> observed, ArrayView<float> history, ArrayView<float> to)
    {
        int world = index / s.Channels, channel = index % s.Channels, age = ages[world * 2], trial = ages[world * 2 + 1];
        history[(world * s.Slots + age % s.Slots) * s.Channels + channel] = observed[world * s.Stride + channel];
        // 値の後ろ半分が、まとまりの番号（Observation.Add）。前の行動は、センサーを通らない。
        var group = (int)observed[s.Worlds * s.Stride + world * s.Stride + channel];
        if (group == Observation.LastActions)
        {
            to[index] = observed[world * s.Stride + channel];
            return;
        }
        float delay = 0, noise = 0, bias = 0, step = 0, loss = 0;
        var noisy = -1;
        for (var i = 0; i < (int)rules.Length; i++)
        {
            var r = rules[i];
            if (r.Target != 0 && r.Target != group)
                continue;
            var value = Drawn(r, s.Seed, world, trial);
            if (r.Kind == (int)Kind.SensorDelay)
                delay += value;
            else if (r.Kind == (int)Kind.SensorNoise)
            {
                noise = XMath.Sqrt(noise * noise + value * value);
                noisy = r.Number;
            }
            else if (r.Kind == (int)Kind.SensorBias)
                // 値の番号ごとに違うずれにする。
                bias += Drawn(r, Randomness.Mix(s.Seed, (uint)channel, 13), world, trial);
            else if (r.Kind == (int)Kind.SensorStep)
                step = XMath.Max(step, value);
            else
                loss = 1 - (1 - loss) * (1 - value);
        }
        var late = XMath.Max(age - (int)XMath.Floor(delay / s.Step + 0.5f), 0);
        var arrived = XMath.Max(Arrived(late, loss, s.Seed, world, trial, channel), 0);
        var result = history[(world * s.Slots + arrived % s.Slots) * s.Channels + channel] + bias;
        if (noise > 0)
            result += noise * Randomness.Normal(Sample(s.Seed, noisy, world, trial, channel, arrived), 17, 1);
        if (step > 0)
            result = XMath.Floor(result / step + 0.5f) * step;
        to[index] = result;
    }

    private static void RememberKernel(Index1D index, Shape s, ArrayView<int> ages, ArrayView<float> actions, ArrayView<float> history)
    {
        int world = index / s.Channels, channel = index % s.Channels;
        history[(world * s.Slots + ages[world * 2] % s.Slots) * s.Channels + channel] = XMath.Clamp(actions[index], -1f, 1f);
    }

    private static void SendKernel(Index1D index, Shape s, ArrayView<Rule> rules, ArrayView<int> ages, ArrayView<float> history, ArrayView<float> lagged, ArrayView<float> to,
        ArrayView<float> strength, ArrayView<float> loaded)
    {
        int world = index / s.Channels, channel = index % s.Channels, age = ages[world * 2], trial = ages[world * 2 + 1];
        float delay = 0, noise = 0, step = 0, loss = 0, lag = 0, strong = 1;
        var noisy = -1;
        for (var i = 0; i < (int)rules.Length; i++)
        {
            var r = rules[i];
            if (r.Target >= 0 && r.Target != channel)
                continue;
            var value = Drawn(r, s.Seed, world, trial);
            if (r.Kind == (int)Kind.ActionDelay)
                delay += value;
            else if (r.Kind == (int)Kind.ActionNoise)
            {
                noise = XMath.Sqrt(noise * noise + value * value);
                noisy = r.Number;
            }
            else if (r.Kind == (int)Kind.ActionStep)
                step = XMath.Max(step, value);
            else if (r.Kind == (int)Kind.ActionLoss)
                loss = 1 - (1 - loss) * (1 - value);
            else if (r.Kind == (int)Kind.MotorLag)
                lag += value;
            else
                strong *= value;
        }
        // この回の指令が届くのは、遅れの分だけ物理のステップが進んでから。それまでは、前の指令が続く。
        var waiting = (int)XMath.Floor(delay / s.TickTime + 0.5f) - s.Tick;
        var source = waiting > 0 ? age - (waiting + s.Every - 1) / s.Every : age;
        var arrived = source < 0 ? -1 : Arrived(source, loss, s.Seed + 1, world, trial, channel);
        float result = 0;
        if (arrived >= 0)
        {
            result = history[(world * s.Slots + arrived % s.Slots) * s.Channels + channel];
            if (noise > 0)
                result += noise * Randomness.Normal(Sample(s.Seed, noisy, world, trial, channel, arrived), 19, 1);
            if (step > 0)
                result = XMath.Floor(result / step + 0.5f) * step;
            result = XMath.Clamp(result, -1f, 1f);
        }
        if (lag > 0)
        {
            // 1次遅れ。指令が一定の間の解（指数関数）で進める。試しの初めは、指令 0 から。
            var before = age == 0 && s.Tick == 0 ? 0 : lagged[index];
            result = before + (result - before) * (1 - XMath.Exp(-s.TickTime / lag));
            lagged[index] = result;
        }
        to[index] = result;
        strength[index] = strong;
        loaded[index] = result * strong / s.Reserve;
    }

    private static void RedrawKernel(Index1D index, Shape s, ArrayView<Rule> rules, ArrayView<int> fields, ArrayView<int> ages, ArrayView<float> to)
    {
        var slots = (int)fields.Length;
        int world = index / slots, slot = index % slots, trial = ages[world * 2 + 1];
        var field = fields[slot];
        var result = field is (int)ScaledProperty.Mass or (int)ScaledProperty.Grip ? 1f : 0f;
        for (var i = 0; i < (int)rules.Length; i++)
        {
            var r = rules[i];
            if (r.Target != slot)
                continue;
            var value = Drawn(r, s.Seed, world, trial);
            if (field is (int)ScaledProperty.Mass or (int)ScaledProperty.Grip)
                result *= value;
            else if (field == (int)ScaledProperty.JointFriction)
                result += value;
            else
                result = result > 0 ? XMath.Min(result, value) : value;
        }
        to[index] = result;
    }

    private static void WeakenKernel(Index1D index, int actions, float reserve, ArrayView<float> strength, ArrayView<JointGoal> goals, ArrayView<int> moves)
    {
        var joints = (int)moves.Length;
        var goal = goals[index];
        // 上限は reserve 倍で登録してあるので、ここで掛けた値がそのまま使われる。
        goal.Torque *= strength[index / joints * actions + moves[index % joints]];
        goals[index] = goal;
    }
}
