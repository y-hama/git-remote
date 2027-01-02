using System.Collections.Immutable;
using System.Diagnostics;

namespace UniPhys.Core;

/// <summary>
/// 計算の細かさ。0 が、そのデバイスの標準。1段階上げるごとに、格子の幅を 1/√2 にする（3次元の格子の数は約2.8倍）。
/// 格子を使う計算だけが変わる。
/// </summary>
public static class Detail
{
    public const int Coarsest = -2, Finest = 2;

    /// <summary>標準に対する格子の幅の比。</summary>
    public static double Width(int level) => Math.Pow(2, -0.5 * level);
}

/// <summary>物理の計算が使っている格子1種類。</summary>
/// <param name="Cells">格子の数。</param>
/// <param name="Size">格子の幅 [m]。複数あれば、最も粗いもの。</param>
public sealed record GridUse(LocalizedText Name, long Cells, double Size);

/// <summary>いちばん細かい計算との差。同じ時刻どうしを比べた、最も大きい値。</summary>
/// <param name="Position">物体の位置の差 [m]。</param>
/// <param name="Energy">運動、変形、位置、熱のエネルギーの差の合計 ÷ いちばん細かい計算のエネルギーの大きさ。エネルギーが動かなければ null。</param>
/// <param name="Temperature">平均の温度の差 [K]。温度を計算しなければ null。</param>
public sealed record DetailDifference(double Position, double? Energy, double? Temperature)
{
    /// <summary>いちばん細かい計算で、物体が初めの位置から動いた、最も大きい距離 [m]。位置の差の大きさを比べる基準。</summary>
    public double Motion { get; init; }
}

/// <summary>1つの細かさで測った結果。</summary>
public sealed record DetailMeasure(int Level)
{
    public ImmutableArray<GridUse> Grids { get; init; } = [];
    /// <summary>計算の準備にかかった時間 [s]。</summary>
    public double Preparation { get; init; }
    /// <summary>1ステップの計算にかかる時間 [s]。</summary>
    public double StepSeconds { get; init; }
    /// <summary>1ステップで進む、シミュレーションの時間 [s]。</summary>
    public double TimeStep { get; init; }
    /// <summary>進めた、シミュレーションの時間 [s]。</summary>
    public double Reached { get; init; }
    /// <summary>実時間に対する速さ。1 なら、現実と同じ速さで進む。</summary>
    public double Speed => StepSeconds > 0 ? TimeStep / StepSeconds : 0;
    /// <summary>いちばん細かい計算では null。</summary>
    public DetailDifference? Difference { get; init; }
    /// <summary>進めた間の、保存則の破れの最大。</summary>
    public double MassError { get; init; }
    public double MomentumError { get; init; }
    public double EnergyError { get; init; }
    /// <summary>シミュレーションの1秒ぶんに、要素を更新する回数と、読み書きするバイト数の目安。数えなければ 0。</summary>
    public double Updates { get; init; }
    public double Bytes { get; init; }
    /// <summary>この細かさで計算できなかった理由。</summary>
    public LocalizedText? Failure { get; init; }
}

/// <summary>
/// 同じシーンを、細かさを変えて時刻0から計算し、速さと誤差を測る。どの物理の計算にも使える。
/// </summary>
/// <remarks>
/// いちばん細かい段階を先に、決めた時間だけ進める。ほかの段階は同じシミュレーション時刻まで進め、
/// その間の位置、エネルギー、温度を、いちばん細かい段階と比べる。
/// </remarks>
public static class DetailStudy
{
    /// <summary>差を比べる時刻の数の上限。</summary>
    private const int samples = 32;
    private const int mostSteps = 100_000;

    private sealed record Seen(double Time, ImmutableDictionary<Guid, Vector3D> Positions, double Kinetic, double Elastic, double Potential, double Heat, double? Temperature);

    /// <param name="make">指定した細かさの、時刻0の計算を作る。</param>
    /// <param name="synchronize">デバイスの計算が終わるのを待つ。</param>
    /// <param name="finest">測る、いちばん細かい段階。</param>
    /// <param name="budget">いちばん細かい段階を進める、実際の時間 [s]。</param>
    /// <returns>測り終えた順（細かい順）の結果。格子を使わないシーンでは、Grids が空の1件だけ。</returns>
    /// <param name="counted">ここまでに数えた計算量（更新の回数、バイト数）。省くと数えない。</param>
    /// <param name="until">比べるシミュレーションの時間の上限 [s]。長く進むほど、わずかな違いが広がるので、軽い場面が時間いっぱい進まないようにする。</param>
    /// <param name="always">格子を使わない計算も、段階ごとに比べる（<paramref name="make"/> が時間の刻みを変える時）。</param>
    public static IEnumerable<DetailMeasure> Run(Func<int, IWorld> make, Action synchronize, int finest, double budget, CancellationToken cancel = default,
        Func<(double Updates, double Bytes)>? counted = null, bool always = false, double until = double.PositiveInfinity)
    {
        Reference? reference = null;
        for (var level = Math.Min(finest, Detail.Finest); level >= Detail.Coarsest; level--)
        {
            cancel.ThrowIfCancellationRequested();
            var measure = Measure(make, synchronize, level, budget, reference, cancel, out var made, counted, always, until);
            yield return measure;
            if (measure.Failure is null)
            {
                if (measure.Grids.IsEmpty && !always)
                    yield break;
                reference ??= made;
            }
        }
    }

    /// <summary>いちばん細かい段階の記録。</summary>
    /// <param name="Looked">状態を見たすべての時刻。保存則の破れの基準は見た状態の最大で決まる計算があるので、ほかの段階も同じ時刻に見る。</param>
    /// <param name="Samples">差を比べる時刻の状態。</param>
    private sealed record Reference(List<double> Looked, List<Seen> Samples);

    private static DetailMeasure Measure(Func<int, IWorld> make, Action synchronize, int level, double budget, Reference? reference, CancellationToken cancel, out Reference made,
        Func<(double Updates, double Bytes)>? counted, bool always, double until)
    {
        List<double> looked = [];
        List<Seen> record = [];
        made = new(looked, record);
        var result = new DetailMeasure(level);
        try
        {
            var preparation = Stopwatch.StartNew();
            using var world = make(level);
            var first = world.Look();
            synchronize();
            result = result with { Preparation = preparation.Elapsed.TotalSeconds, TimeStep = world.TimeStep };
            if (world.Grids.Count == 0 && !always)
                return result;
            var (updates, bytes) = (0.0, 0.0);
            var clock = new Stopwatch();
            var warm = TimeSpan.Zero;
            var steps = 0;
            var (mass, momentum, energy) = (0.0, 0.0, 0.0);
            var start = first.Total.PotentialEnergy;

            Seen Look()
            {
                var view = world.Look();
                looked.Add(steps * world.TimeStep);
                (mass, momentum, energy) = (Math.Max(mass, Math.Abs(view.Total.MassError)), Math.Max(momentum, Math.Abs(view.Total.MomentumError)), Math.Max(energy, Math.Abs(view.Total.EnergyError)));
                return new(steps * world.TimeStep, view.Poses.ToImmutableDictionary(p => p.Key, p => p.Value.Position),
                    view.Total.KineticEnergy, view.Total.ElasticEnergy, view.Total.PotentialEnergy - start, view.Total.Heat, view.Total.Temperature);
            }

            void Advance()
            {
                cancel.ThrowIfCancellationRequested();
                var (u, b) = counted?.Invoke() ?? default;
                clock.Start();
                world.Step();
                synchronize();
                clock.Stop();
                var (now, read) = counted?.Invoke() ?? default;
                (updates, bytes) = (updates + now - u, bytes + read - b);
                // 初めのステップは、カーネルの準備を含むことがある。
                if (++steps == 1)
                    warm = clock.Elapsed;
            }

            var difference = reference is null ? null : new DetailDifference(0, null, null);
            record.Add(Look());
            if (reference is null)
            {
                var wall = Stopwatch.StartNew();
                var stride = 1;
                while (world.Halt is null && steps < mostSteps && (steps < 3 || steps * world.TimeStep < until * (1 - 1e-9) && wall.Elapsed.TotalSeconds < budget))
                {
                    Advance();
                    if (steps % stride != 0)
                        continue;
                    record.Add(Look());
                    if (record.Count > samples)
                    {
                        // 全体の形を残すように、1つおきに間引く。
                        for (var i = record.Count - 2; i > 0; i -= 2)
                            record.RemoveAt(i);
                        stride *= 2;
                    }
                }
                if (record[^1].Time < steps * world.TimeStep)
                    record.Add(Look());
            }
            else
            {
                var scale = reference.Samples.Max(x => Math.Abs(x.Kinetic) + Math.Abs(x.Elastic) + Math.Abs(x.Potential) + Math.Abs(x.Heat));
                var expected = reference.Samples.ToDictionary(x => x.Time);
                var initial = reference.Samples[0].Positions;
                var motion = reference.Samples.SelectMany(x => x.Positions).Max(p => initial.TryGetValue(p.Key, out var from) ? (p.Value - from).Length : (double?)0) ?? 0;
                var wall = Stopwatch.StartNew();
                Seen before = record[0], after = record[0];
                foreach (var time in reference.Looked.Skip(1))
                {
                    // 粗い格子が遅くなることは少ないが、止まらない場合に備えて打ち切る。
                    while (after.Time < time && world.Halt is null && steps < mostSteps && wall.Elapsed.TotalSeconds < 4 * budget + 10)
                    {
                        var crosses = (steps + 1) * world.TimeStep >= time;
                        if (crosses)
                            before = after.Time == steps * world.TimeStep ? after : Look();
                        Advance();
                        if (crosses)
                            after = Look();
                    }
                    if (after.Time < time * (1 - 1e-9))
                        break;
                    if (expected.TryGetValue(time, out var target))
                        difference = Compare(difference!, before, after, target, scale) with { Motion = motion };
                }
            }

            var each = steps > 1 ? (clock.Elapsed - warm).TotalSeconds / (steps - 1) : clock.Elapsed.TotalSeconds / Math.Max(1, steps);
            return result with
            {
                // 物体のまわりだけに用意する格子は、動かしてから数が決まる。
                Updates = steps > 0 ? updates / (steps * world.TimeStep) : 0, Bytes = steps > 0 ? bytes / (steps * world.TimeStep) : 0,
                Grids = [.. world.Grids], StepSeconds = each, Reached = steps * world.TimeStep, Difference = difference,
                MassError = mass, MomentumError = momentum, EnergyError = energy, Failure = world.Halt,
            };
        }
        catch (WorldException e)
        {
            return result with { Failure = e.Error.Message };
        }
        catch (Exception e) when (e is not OperationCanceledException)
        {
            // デバイスのメモリが足りない場合などでも、ほかの段階は測る。
            return result with { Failure = new($"このデバイスでは計算できません（{e.Message}）", $"This device cannot compute it ({e.Message})") };
        }
    }

    /// <summary>after と before の間を target の時刻で補い、差の最大を更新する。</summary>
    private static DetailDifference Compare(DetailDifference most, Seen before, Seen after, Seen target, double scale)
    {
        var t = after.Time > before.Time ? Math.Clamp((target.Time - before.Time) / (after.Time - before.Time), 0, 1) : 1;
        double Mix(double a, double b) => a + (b - a) * t;
        var position = most.Position;
        foreach (var (id, expected) in target.Positions)
            if (before.Positions.TryGetValue(id, out var a) && after.Positions.TryGetValue(id, out var b))
                position = Math.Max(position, (a + (b - a) * t - expected).Length);
        double? energy = most.Energy;
        if (scale > 1e-12)
            energy = Math.Max(energy ?? 0, (Math.Abs(Mix(before.Kinetic, after.Kinetic) - target.Kinetic) + Math.Abs(Mix(before.Elastic, after.Elastic) - target.Elastic)
                + Math.Abs(Mix(before.Potential, after.Potential) - target.Potential) + Math.Abs(Mix(before.Heat, after.Heat) - target.Heat)) / scale);
        var temperature = most.Temperature;
        if (before.Temperature is { } low && after.Temperature is { } high && target.Temperature is { } exact)
            temperature = Math.Max(temperature ?? 0, Math.Abs(Mix(low, high) - exact));
        return most with { Position = position, Energy = energy, Temperature = temperature };
    }
}
