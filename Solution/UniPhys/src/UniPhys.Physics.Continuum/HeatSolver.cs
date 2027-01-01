using System.Numerics;
using UniPhys.Compute;
using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>1つの格子が持つ、熱の容量と通り道。</summary>
public struct HeatCell<T> where T : unmanaged, INumber<T>
{
    /// <summary>1 K 温めるのに要る熱 [J/K]。</summary>
    public T Capacity;
    /// <summary>座標の小さい側と大きい側の隣へ、温度差 1 K で流れる熱 [W/K]。隣が無ければ 0。</summary>
    public Vec3<T> Lower, Upper;
    /// <summary>表面の面積 [m²]。</summary>
    public T Surface;
    /// <summary>格子の中の物の真ん中から表面までの、熱の通りにくさ [m²·K/W]。</summary>
    public T Depth;
    /// <summary>放射率 × ステファン–ボルツマン定数。</summary>
    public T Glow;
    /// <summary>外側の温度と、触れている気体や液体が運ぶ熱。</summary>
    public T Outside, Transfer;
    /// <summary>すべて融かすのに要る熱 [J] と、融ける温度。</summary>
    public T Latent, Melting;
    /// <summary>隣の格子の番号。</summary>
    public int LowerX, UpperX, LowerY, UpperY, LowerZ, UpperZ;
}

/// <summary>他の物体に触れている格子の、今の様子。</summary>
public struct HeatTouch<T> where T : unmanaged, INumber<T>
{
    /// <summary>何にも触れていない表面の面積 [m²]。</summary>
    public T Bare;
    /// <summary>触れている相手の、HeatLink での始めの番号と数。</summary>
    public int First, Count;
}

/// <summary>触れている相手の格子と、温度差 1 K で流れる熱 [W/K]。</summary>
public struct HeatLink<T> where T : unmanaged, INumber<T>
{
    public T Path;
    public int Other;
}

/// <summary>
/// 固体の中と、触れ合う固体の間の熱伝導（フーリエの法則）と、表面からの放熱。すべての物体を1つの連立方程式で解く。
/// </summary>
/// <remarks>陰的な2次精度の方法（L 安定の Rosenbrock 法）で進める。刻みは、安定のためではなく、見たい変化の速さで決めてよい。</remarks>
public sealed class HeatSolver<T, TReal> : IDisposable
    where T : unmanaged, INumber<T>
    where TReal : unmanaged, IReal<T>
{
    private const int MostIterations = 2000;
    /// <summary>物の境目がある格子を、1辺で幾つに分けて数えるか。粗いと、表面の面積が足りなくなる（4つなら球で 4%、12 なら 1%）。</summary>
    private const int parts = 12;
    /// <summary>格子に物の境目があるかを、1辺で幾つおきの点で調べるか。</summary>
    private const int probes = 4;
    /// <summary>融けている途中の格子の、熱容量に掛ける値。</summary>
    private const double Mush = 1e6;
    /// <summary>
    /// 温度で変わる性質を読み直す、温度の変化 [K]。これより小さい間は、前の値を使う。
    /// 表の値は 1 K で 1% も変わらないので、この遅れによる値の誤差は 0.5% より小さい。熱の量は、これによらず保つ。
    /// </summary>
    private const double Stale = 0.5;
    /// <summary>融けている格子を決め直す回数の上限。</summary>
    private const int rounds = 50;
    /// <summary>定まらないステップを半分に分ける回数の上限。</summary>
    private const int mostHalvings = 8;
    /// <summary>
    /// 融けるステップの連立方程式は、残りの割合をこの分だけ小さくする。ステップが長いと、割合が同じままでは温度が大きく外れる
    /// （長いステップの試験で、1e-5 では数万 K 外れ、1e-6 では 0.001 K 以内）。
    /// </summary>
    private const double MeltTighten = 0.1;
    /// <summary>1 − 1/√2。</summary>
    private const double gamma = 0.29289321881345254;

    private readonly double origin, tolerance;
    private readonly int blockSize, blocks;
    private readonly Accelerator accelerator;
    private readonly HeatShape[] shapes;
    private readonly int[] starts;
    private readonly HeatCell<double>[] made;
    private readonly double[] given;
    /// <summary>今の温度で読んだ性質。温度で変わる物が無ければ、made と同じ値。</summary>
    private readonly HeatCell<double>[] live;
    private readonly HeatCurves?[] curves;
    private readonly int[] owner;
    private readonly bool varies;
    /// <summary>性質を読んだ時の温度 [K]。</summary>
    private readonly double[] read;
    private (IReadOnlyList<(int A, int B, double Area)> Pairs, (int Cell, double Area)[] Wet) touched = ([], []);
    private bool isGiven;
    private readonly MemoryBuffer1D<HeatCell<T>, Stride1D.Dense> cells;
    private readonly MemoryBuffer1D<HeatTouch<T>, Stride1D.Dense> touches;
    private MemoryBuffer1D<HeatLink<T>, Stride1D.Dense> links;
    /// <summary>融けた割合。</summary>
    private readonly MemoryBuffer1D<T, Stride1D.Dense> melted, now;
    private readonly MemoryBuffer1D<int, Stride1D.Dense> changed;
    private readonly bool melts;
    private readonly MemoryBuffer1D<T, Stride1D.Dense> warmth, trial, first, second, diagonal, residual, direction, image, source, sums;
    private readonly Reduction<T> reduction;

    private readonly Action<Index1D, int, T, T, T, ArrayView<HeatCell<T>>, ArrayView<HeatTouch<T>>, ArrayView<HeatLink<T>>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>> flow;
    private readonly Action<Index1D, int, T, ArrayView<HeatCell<T>>, ArrayView<HeatTouch<T>>, ArrayView<HeatLink<T>>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>> apply;
    private readonly Action<Index1D, int, T, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>> descend;
    private readonly Action<Index1D, int, T, ArrayView<T>, ArrayView<T>, ArrayView<T>> aim;
    private readonly Action<Index1D, int, T, T, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>> combine;
    private readonly Action<Index1D, int, T, ArrayView<HeatCell<T>>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<int>>? change;

    /// <param name="tolerance">連立方程式を解く時に許す、残りの割合。</param>
    public HeatSolver(Accelerator accelerator, IReadOnlyList<HeatBody> bodies, double tolerance = 1e-5)
    {
        (this.accelerator, this.tolerance) = (accelerator, tolerance);
        shapes = [.. bodies.Select(b => new HeatShape(b))];
        starts = new int[shapes.Length + 1];
        for (var b = 0; b < shapes.Length; b++)
            starts[b + 1] = starts[b] + shapes[b].Cells.Length;
        var count = starts[^1];
        made = [.. shapes.SelectMany((s, b) => s.Cells.Select(c => c with
        {
            LowerX = c.LowerX + starts[b], UpperX = c.UpperX + starts[b], LowerY = c.LowerY + starts[b], UpperY = c.UpperY + starts[b], LowerZ = c.LowerZ + starts[b], UpperZ = c.UpperZ + starts[b],
        }))];
        var initial = new double[count];
        for (var b = 0; b < shapes.Length; b++)
            for (var i = 0; i < shapes[b].Ids.Length; i++)
                if (shapes[b].Ids[i] is >= 0 and var id)
                    initial[starts[b] + id] = bodies[b].Temperature(bodies[b].Grid.Center(i));
        blockSize = BlockSize.For(accelerator, count);
        blocks = (count + blockSize - 1) / blockSize;
        Capacity = made.Sum(c => c.Capacity);
        // 単精度でも小さな温度差を失わないよう、平均の温度からの差で計算する。
        origin = initial.Select((t, i) => t * made[i].Capacity).Sum() / Capacity;
        live = [.. made];
        curves = [.. bodies.Select(b => b.Curves)];
        varies = curves.Any(c => c is not null);
        owner = new int[count];
        for (var b = 0; b < shapes.Length; b++)
            Array.Fill(owner, b, starts[b], starts[b + 1] - starts[b]);
        read = [.. Enumerable.Range(0, count).Select(i => curves[owner[i]]?.Reference ?? initial[i])];
        cells = accelerator.Allocate1D(Array.ConvertAll(made, Device));
        touches = accelerator.AllocateZeroed<HeatTouch<T>>(count);
        links = accelerator.AllocateZeroed<HeatLink<T>>(16);
        Touch([]);
        warmth = accelerator.Allocate1D(Array.ConvertAll(initial, t => TReal.From(t - origin)));
        MemoryBuffer1D<T, Stride1D.Dense> Empty() => accelerator.Allocate1D(new T[count]);
        (trial, first, second, diagonal, residual, direction, image, source) = (Empty(), Empty(), Empty(), Empty(), Empty(), Empty(), Empty(), Empty());
        melts = made.Any(c => c.Latent > 0);
        melted = accelerator.Allocate1D(Array.ConvertAll([.. initial.Index()], t => made[t.Index].Latent > 0 && t.Item > made[t.Index].Melting ? T.One : T.Zero));
        (now, changed) = (Empty(), accelerator.AllocateZeroed<int>(1));
        if (melts)
            change = accelerator.LoadKernel<int, T, ArrayView<HeatCell<T>>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<int>>(ChangeBlock);
        given = new double[count];
        sums = accelerator.AllocateZeroed<T>(blocks);
        reduction = new(accelerator);
        flow = accelerator.LoadKernel<int, T, T, T, ArrayView<HeatCell<T>>, ArrayView<HeatTouch<T>>, ArrayView<HeatLink<T>>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>>(FlowBlock);
        apply = accelerator.LoadKernel<int, T, ArrayView<HeatCell<T>>, ArrayView<HeatTouch<T>>, ArrayView<HeatLink<T>>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>>(ApplyBlock);
        descend = accelerator.LoadKernel<int, T, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>>(DescendBlock);
        aim = accelerator.LoadKernel<int, T, ArrayView<T>, ArrayView<T>, ArrayView<T>>(AimBlock);
        combine = accelerator.LoadKernel<int, T, T, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>>(CombineBlock);
    }

    private HeatCell<T> Device(HeatCell<double> c)
    {
        static Vec3<T> Real(Vec3<double> v) => new(TReal.From(v.X), TReal.From(v.Y), TReal.From(v.Z));
        return new HeatCell<T>
        {
            Capacity = TReal.From(c.Capacity), Lower = Real(c.Lower), Upper = Real(c.Upper), Surface = TReal.From(c.Surface), Depth = TReal.From(c.Depth), Glow = TReal.From(c.Glow),
            Outside = TReal.From(c.Outside - origin), Transfer = TReal.From(c.Transfer), Latent = TReal.From(c.Latent), Melting = TReal.From(c.Melting - origin),
            LowerX = c.LowerX, UpperX = c.UpperX, LowerY = c.LowerY, UpperY = c.UpperY, LowerZ = c.LowerZ, UpperZ = c.UpperZ,
        };
    }

    /// <summary>温度が変わった分、熱伝導率と比熱を読み直す。</summary>
    private void Reread()
    {
        var now = Temperatures();
        if (!now.Where((t, i) => curves[owner[i]] is not null && Math.Abs(t - read[i]) > Stale).Any())
            return;
        var conducts = new double[made.Length];
        for (var i = 0; i < made.Length; i++)
        {
            conducts[i] = 1;
            if (curves[owner[i]] is not { } curve)
                continue;
            read[i] = now[i];
            if (curve.Conductivity is { } k)
                conducts[i] = k.At(now[i]) / k.At(curve.Reference);
        }
        for (var i = 0; i < made.Length; i++)
        {
            if (curves[owner[i]] is not { } curve)
                continue;
            var (c, own) = (made[i], conducts[i]);
            // 隣との熱の通り道は、2つの格子の抵抗の直列。同じ物の中なので、比の調和平均を掛ける。
            double Path(double path, int other) => path * 2 * own * conducts[other] / (own + conducts[other]);
            live[i] = c with
            {
                Capacity = curve.Capacity is { } heat ? c.Capacity * heat.At(read[i]) / heat.At(curve.Reference) : c.Capacity,
                Depth = c.Depth / own,
                Lower = new(Path(c.Lower.X, c.LowerX), Path(c.Lower.Y, c.LowerY), Path(c.Lower.Z, c.LowerZ)),
                Upper = new(Path(c.Upper.X, c.UpperX), Path(c.Upper.Y, c.UpperY), Path(c.Upper.Z, c.UpperZ)),
            };
        }
        cells.CopyFromCPU(Array.ConvertAll(live, Device));
        Touch(touched.Pairs, touched.Wet);
    }

    /// <summary>
    /// 1ステップで受けた熱（読んだ比熱 × 温度の変化）を、比熱の表の積分に直す。比熱がステップの途中で変わっても、熱の量が保たれる。
    /// </summary>
    private void Settle(double[] before)
    {
        var after = Temperatures();
        var changed = false;
        for (var i = 0; i < made.Length; i++)
            if (curves[owner[i]]?.Capacity is { } heat && after[i] != before[i])
            {
                after[i] = heat.Raise(before[i], heat.At(read[i]) * (after[i] - before[i]));
                changed = true;
            }
        if (changed)
            warmth.CopyFromCPU(Array.ConvertAll(after, t => TReal.From(t - origin)));
    }

    /// <summary>融ける物がある時、このステップで融けたり固まったりしうるか。</summary>
    private bool Crossed(double[] temperatures)
    {
        var share = melted.GetAsArray1D();
        for (var i = 0; i < made.Length; i++)
        {
            if (made[i].Latent <= 0)
                continue;
            var part = TReal.ToDouble(share[i]);
            if (part > 0 && part < 1 || part == 0 && temperatures[i] > made[i].Melting || part == 1 && temperatures[i] < made[i].Melting)
                return true;
        }
        return false;
    }

    public double Time { get; private set; }
    /// <summary>連立方程式を解くための繰り返しの、これまでの合計。</summary>
    public long Iterations { get; private set; }
    /// <summary>反復の上限に達し、目標まで解けなかった連立方程式の数。0 でなければ、結果にその分の解き残しがある。</summary>
    public long Unfinished { get; private set; }
    /// <summary>すべての物体を 1 K 温めるのに要る熱 [J/K]。</summary>
    public double Capacity { get; }

    public int CellCount => made.Length;
    public HeatPatch[] Patches(int body) => shapes[body].Patches;
    /// <summary>物体の、格子の角から測った位置にある格子の番号。物が無ければ −1。</summary>
    public int Find(int body, Vector3D p) => shapes[body].Find(p) is >= 0 and var id ? starts[body] + id : -1;
    public int Start(int body) => starts[body];
    /// <summary>格子の中の物の真ん中から表面までの、熱の通りにくさ [m²·K/W] と、1 K 温めるのに要る熱 [J/K]。</summary>
    public (double Depth, double Capacity) Skin(int cell) => (live[cell].Depth, live[cell].Capacity);

    /// <summary>触れている格子の組と、その面積を置き換える。触れた所の表面は、外へ熱を出さなくなる。</summary>
    /// <param name="wet">水に覆われた表面を持つ格子と、その面積。空気へは熱を出さない。水とのやり取りは Add で加える。</param>
    public void Touch(IReadOnlyList<(int A, int B, double Area)> pairs, IEnumerable<(int Cell, double Area)>? wet = null)
    {
        touched = (pairs, wet?.ToArray() ?? []);
        var bare = Array.ConvertAll(made, c => c.Surface);
        foreach (var (cell, area) in touched.Wet)
            bare[cell] -= area;
        var both = new List<(int From, int To, double Path)>();
        foreach (var (a, b, area) in pairs)
        {
            (bare[a], bare[b]) = (bare[a] - area, bare[b] - area);
            var path = area / (live[a].Depth + live[b].Depth);
            both.Add((a, b, path));
            both.Add((b, a, path));
        }
        both.Sort((x, y) => x.From.CompareTo(y.From));
        var table = new HeatTouch<T>[made.Length];
        for (var i = 0; i < table.Length; i++)
            table[i].Bare = TReal.From(Math.Max(0, bare[i]));
        for (var k = 0; k < both.Count; k++)
            if (table[both[k].From].Count++ == 0)
                table[both[k].From].First = k;
        touches.CopyFromCPU(table);
        if (links.Length < both.Count)
        {
            links.Dispose();
            links = accelerator.AllocateZeroed<HeatLink<T>>(both.Count * 2);
        }
        if (both.Count > 0)
            links.View.SubView(0, both.Count).CopyFromCPU([.. both.Select(l => new HeatLink<T> { Other = l.To, Path = TReal.From(l.Path) })]);
    }

    /// <summary>物体が今は無い間は、外（周りの空気や放射）とのやり取りを止め、温度を保つ。</summary>
    public void Show(int body, bool present)
    {
        var (from, count) = (starts[body], starts[body + 1] - starts[body]);
        if (count == 0)
            return;
        var changed = new HeatCell<T>[count];
        cells.View.SubView(from, count).CopyToCPU(changed);
        for (var i = 0; i < count; i++)
        {
            (changed[i].Glow, changed[i].Transfer) = present ? (TReal.From(made[from + i].Glow), TReal.From(made[from + i].Transfer)) : (T.Zero, T.Zero);
            (live[from + i].Glow, live[from + i].Transfer) = present ? (made[from + i].Glow, made[from + i].Transfer) : (0, 0);
        }
        cells.View.SubView(from, count).CopyFromCPU(changed);
    }

    /// <summary>次の Step の間に、格子へ一様に熱 [J] を加える。</summary>
    public void Add(int cell, double heat)
    {
        given[cell] += heat;
        isGiven = true;
    }

    public void Step(double time)
    {
        var part = TReal.From(gamma * time);
        if (isGiven)
            source.CopyFromCPU(Array.ConvertAll(given, g => TReal.From(g / time)));
        if (varies)
            Reread();
        // 融ける物があっても、このステップで融けも固まりもしなければ、2次精度の方法で進める。
        var before = melts || varies ? Temperatures() : null;
        if (melts && Crossed(before!))
            Melt(time);
        else
        {
            var saved = melts ? warmth.GetAsArray1D() : null;
            Conduct(time, part);
            if (melts && Crossed(Temperatures()))
            {
                warmth.CopyFromCPU(saved!);
                Melt(time);
            }
            else if (varies)
                Settle(before!);
        }
        Time += time;
        if (isGiven)
        {
            Array.Clear(given);
            source.MemSetToZero();
            isGiven = false;
        }
    }

    private void Conduct(double time, T part)
    {
        // (C − γΔt J) k₁ = F(u)、(C − γΔt J) k₂ = F(u + Δt k₁) − 2C k₁、u ← u + Δt (3k₁ + k₂)/2。J は u での傾き。
        flow(blocks, blockSize, T.Zero, part, TReal.From(origin), cells.View, touches.View, links.View, source.View, melted.View, warmth.View, first.View, residual.View, diagonal.View);
        Solve(part, first);
        combine(blocks, blockSize, TReal.From(time), T.Zero, warmth.View, first.View, second.View, trial.View);
        flow(blocks, blockSize, TReal.From(-2), T.Zero, TReal.From(origin), cells.View, touches.View, links.View, source.View, melted.View, trial.View, first.View, residual.View, diagonal.View);
        Solve(part, second);
        combine(blocks, blockSize, TReal.From(1.5 * time), TReal.From(0.5 * time), warmth.View, first.View, second.View, warmth.View);
    }

    /// <summary>
    /// 融ける物を含む時の1ステップ。ステップの終わりの温度で熱を流す（後退オイラー法）。
    /// どの格子が融けている途中かを仮に決めて解き、変わった格子が無くなるまで繰り返す。繰り返しの途中で止めても、熱の総量は変わらない。
    /// </summary>
    /// <remarks>
    /// 1ステップが格子の熱の伝わる時間よりずっと長いと、融けている格子の決め直しが上限まで繰り返しても定まらず、
    /// 温度が大きく外れる。その時は、ステップを半分ずつに分けて解き直す。
    /// </remarks>
    private void Melt(double time, int halved = 0)
    {
        var settled = false;
        warmth.CopyTo(trial);
        melted.CopyTo(now);
        second.MemSetToZero();
        for (var n = 0; n < rounds; n++)
        {
            // (C − Δt J) k = F(u) − C (受けた熱) ÷ Δt
            flow(blocks, blockSize, TReal.From(-1 / time), TReal.From(time), TReal.From(origin), cells.View, touches.View, links.View, source.View, now.View, trial.View, second.View, residual.View, diagonal.View);
            Solve(TReal.From(time), first, MeltTighten);
            changed.MemSetToZero();
            change!(blocks, blockSize, TReal.From(time), cells.View, first.View, second.View, warmth.View, melted.View, trial.View, now.View, changed.View);
            Rounds = n + 1;
            if (changed.GetAsArray1D()[0] == 0)
            {
                settled = true;
                break;
            }
        }
        if (!settled)
        {
            if (halved < mostHalvings)
            {
                Melt(time / 2, halved + 1);
                Melt(time / 2, halved + 1);
                return;
            }
            Unfinished++;
        }
        trial.CopyTo(warmth);
        now.CopyTo(melted);
    }

    /// <summary>前のステップで、融けている格子を決め直した回数。</summary>
    public int Rounds { get; private set; }

    /// <summary>すべての格子の温度 [K]。</summary>
    public double[] Temperatures() => Array.ConvertAll(warmth.GetAsArray1D(), w => origin + TReal.ToDouble(w));

    /// <summary>物体の格子ごとの温度 [K]。格子の並びは HeatGrid の順で、物が無い所は NaN。</summary>
    public double[] Temperatures(int body)
    {
        var all = Temperatures();
        return Array.ConvertAll(shapes[body].Ids, id => id < 0 ? double.NaN : all[starts[body] + id]);
    }

    /// <summary>物体ごとの、平均と最高の温度 [K]。</summary>
    public (double Mean, double Highest)[] Look()
    {
        var all = Temperatures();
        return [.. shapes.Select((s, b) =>
        {
            var (sum, whole, highest) = (0.0, 0.0, double.MinValue);
            for (var i = starts[b]; i < starts[b + 1]; i++)
                (sum, whole, highest) = (sum + (all[i] - origin) * made[i].Capacity, whole + made[i].Capacity, Math.Max(highest, all[i]));
            return (origin + sum / whole, highest);
        })];
    }

    /// <summary>物体ごとの、融けた割合。融けない物体では null。</summary>
    public double?[] Molten()
    {
        var all = melts ? Melted() : [];
        return [.. shapes.Select((_, b) =>
        {
            var cells = Enumerable.Range(starts[b], starts[b + 1] - starts[b]);
            return melts && cells.Sum(i => made[i].Latent) is > 0 and var whole ? cells.Sum(i => all[i] * made[i].Latent) / whole : (double?)null;
        })];
    }

    /// <summary>基準の温度（時刻0の平均）から測った、すべての物体が持つ熱 [J]。</summary>
    /// <remarks>融けた分の潜熱も含む。</remarks>
    public double Heat() => Enthalpy() + (melts ? melted.GetAsArray1D().Select((f, i) => TReal.ToDouble(f) * made[i].Latent).Sum() : 0);

    private double Enthalpy()
    {
        if (!varies)
            return Sensible();
        var temperatures = Temperatures();
        return made.Index().Sum(c => curves[owner[c.Index]] is { Capacity: { } heat } curve
            ? c.Item.Capacity / heat.At(curve.Reference) * heat.Integral(origin, temperatures[c.Index])
            : c.Item.Capacity * (temperatures[c.Index] - origin));
    }

    private double Sensible() => warmth.GetAsArray1D().Select((w, i) => TReal.ToDouble(w) * made[i].Capacity).Sum();

    public double MeanTemperature() => origin + Sensible() / Capacity;

    /// <summary>格子ごとの、融けた割合。</summary>
    public double[] Melted() => Array.ConvertAll(melted.GetAsArray1D(), TReal.ToDouble);

    public void Dispose()
    {
        cells.Dispose();
        touches.Dispose();
        links.Dispose();
        foreach (var b in new[] { melted, now, warmth, trial, first, second, diagonal, residual, direction, image, source, sums })
            b.Dispose();
        reduction.Dispose();
    }

    /// <summary>対角成分で割った共役勾配法。residual に右辺を置いて呼ぶ。</summary>
    private void Solve(T part, MemoryBuffer1D<T, Stride1D.Dense> answer, double tighten = 1)
    {
        answer.MemSetToZero();
        direction.MemSetToZero();
        aim(blocks, blockSize, T.Zero, diagonal.View, residual.View, direction.View);
        descend(blocks, blockSize, T.Zero, diagonal.View, direction.View, image.View, answer.View, residual.View, sums.View);
        var rate = Sum();
        var goal = rate * tolerance * tolerance * tighten * tighten;
        var n = 0;
        for (; n < MostIterations && rate > goal; n++)
        {
            apply(blocks, blockSize, part, cells.View, touches.View, links.View, diagonal.View, direction.View, image.View, sums.View);
            var curve = Sum();
            // 丸めの範囲まで解けた。
            if (!(curve > 0))
                break;
            descend(blocks, blockSize, TReal.From(rate / curve), diagonal.View, direction.View, image.View, answer.View, residual.View, sums.View);
            var now = Sum();
            aim(blocks, blockSize, TReal.From(now / rate), diagonal.View, residual.View, direction.View);
            rate = now;
            Iterations++;
        }
        if (n == MostIterations && rate > goal)
            Unfinished++;
    }

    private double Sum() => reduction.Read(sums.View, blocks, 1, 1, 1)[0];

    /// <summary>格子に流れ込む熱 [W] に、keep × 容量 × before を足して residual に置く。part が 0 でなければ、連立方程式の対角成分も作る。</summary>
    /// <param name="origin">warmth が 0 の時の温度 [K]。</param>
    private static void FlowBlock(Index1D block, int size, T keep, T part, T origin, ArrayView<HeatCell<T>> cells, ArrayView<HeatTouch<T>> touches, ArrayView<HeatLink<T>> links, ArrayView<T> source, ArrayView<T> melted, ArrayView<T> warmth, ArrayView<T> before, ArrayView<T> residual, ArrayView<T> diagonal)
    {
        var end = XMath.Min((block + 1) * size, cells.IntLength);
        for (var i = block * size; i < end; i++)
        {
            var (c, touch, own) = (cells[i], touches[i], warmth[i]);
            var gained = source[i] + c.Lower.X * (warmth[c.LowerX] - own) + c.Upper.X * (warmth[c.UpperX] - own)
                + c.Lower.Y * (warmth[c.LowerY] - own) + c.Upper.Y * (warmth[c.UpperY] - own) + c.Lower.Z * (warmth[c.LowerZ] - own) + c.Upper.Z * (warmth[c.UpperZ] - own);
            var paths = c.Lower.X + c.Upper.X + c.Lower.Y + c.Upper.Y + c.Lower.Z + c.Upper.Z;
            for (var k = touch.First; k < touch.First + touch.Count; k++)
            {
                gained += links[k].Path * (warmth[links[k].Other] - own);
                paths += links[k].Path;
            }
            if (touch.Bare > T.Zero)
            {
                // 表面の温度は、中から来る熱と外へ出る熱がつり合う所。ニュートン法で求める。
                var (skin, slope, lost, two) = (own, T.Zero, T.Zero, T.One + T.One);
                var far = origin + c.Outside;
                for (var n = 0; n < 4; n++)
                {
                    var hot = origin + skin;
                    slope = c.Transfer + c.Glow * two * two * hot * hot * hot;
                    lost = c.Transfer * (skin - c.Outside) + c.Glow * (skin - c.Outside) * (hot + far) * (hot * hot + far * far);
                    skin -= (skin - own + c.Depth * lost) / (T.One + c.Depth * slope);
                }
                gained -= lost * touch.Bare;
                paths += slope / (T.One + c.Depth * slope) * touch.Bare;
            }
            // 融けている途中の格子は、熱を受けても融ける温度のままでいる。熱容量をとても大きいとして解く。
            var capacity = melted[i] > T.Zero && melted[i] < T.One ? c.Capacity * TReal.From(Mush) : c.Capacity;
            residual[i] = gained + keep * c.Capacity * before[i];
            if (part > T.Zero)
                diagonal[i] = capacity + part * paths;
        }
    }

    /// <summary>image = (C − γΔt J) direction。</summary>
    private static void ApplyBlock(Index1D block, int size, T part, ArrayView<HeatCell<T>> cells, ArrayView<HeatTouch<T>> touches, ArrayView<HeatLink<T>> links, ArrayView<T> diagonal, ArrayView<T> direction, ArrayView<T> image, ArrayView<T> sums)
    {
        var (end, sum) = (XMath.Min((block + 1) * size, cells.IntLength), T.Zero);
        for (var i = block * size; i < end; i++)
        {
            var (c, touch) = (cells[i], touches[i]);
            var near = c.Lower.X * direction[c.LowerX] + c.Upper.X * direction[c.UpperX] + c.Lower.Y * direction[c.LowerY] + c.Upper.Y * direction[c.UpperY]
                + c.Lower.Z * direction[c.LowerZ] + c.Upper.Z * direction[c.UpperZ];
            for (var k = touch.First; k < touch.First + touch.Count; k++)
                near += links[k].Path * direction[links[k].Other];
            var made = diagonal[i] * direction[i] - part * near;
            image[i] = made;
            sum += made * direction[i];
        }
        sums[block] = sum;
    }

    private static void DescendBlock(Index1D block, int size, T step, ArrayView<T> diagonal, ArrayView<T> direction, ArrayView<T> image, ArrayView<T> answer, ArrayView<T> residual, ArrayView<T> sums)
    {
        var (end, sum) = (XMath.Min((block + 1) * size, answer.IntLength), T.Zero);
        for (var i = block * size; i < end; i++)
        {
            answer[i] += direction[i] * step;
            var rest = residual[i] - (step == T.Zero ? T.Zero : image[i] * step);
            residual[i] = rest;
            sum += rest * rest / diagonal[i];
        }
        sums[block] = sum;
    }

    private static void AimBlock(Index1D block, int size, T keep, ArrayView<T> diagonal, ArrayView<T> residual, ArrayView<T> direction)
    {
        var end = XMath.Min((block + 1) * size, direction.IntLength);
        for (var i = block * size; i < end; i++)
            direction[i] = residual[i] / diagonal[i] + direction[i] * keep;
    }

    /// <summary>解いた速さから、ステップの初めから受けた熱（温度の単位）を進め、温度と、融けた割合に振り分ける。</summary>
    /// <param name="melted">ステップの初めの、融けた割合。now が、今の見積もり。</param>
    /// <param name="changed">状態（固体、途中、液体）が変わった格子があれば 1。</param>
    private static void ChangeBlock(Index1D block, int size, T time, ArrayView<HeatCell<T>> cells, ArrayView<T> rate, ArrayView<T> gained, ArrayView<T> warmth, ArrayView<T> melted, ArrayView<T> trial, ArrayView<T> now, ArrayView<int> changed)
    {
        var end = XMath.Min((block + 1) * size, warmth.IntLength);
        for (var i = block * size; i < end; i++)
        {
            var (c, old) = (cells[i], now[i]);
            var mixed = old > T.Zero && old < T.One;
            gained[i] += rate[i] * time * (mixed ? TReal.From(Mush) : T.One);
            if (c.Latent <= T.Zero)
            {
                trial[i] = warmth[i] + gained[i];
                continue;
            }
            // 融ける温度の固体から測った熱を、すべて融かす熱を1として表す。固体は 0 より小さく、液体は 1 より大きい。
            var ratio = c.Capacity / c.Latent;
            var heat = melted[i] + (warmth[i] - c.Melting + gained[i]) * ratio;
            var part = heat < T.Zero ? T.Zero : heat > T.One ? T.One : heat;
            (now[i], trial[i]) = (part, c.Melting + (heat - part) / ratio);
            if (mixed != (part > T.Zero && part < T.One) || !mixed && old != part)
                changed[0] = 1;
        }
    }

    private static void CombineBlock(Index1D block, int size, T a, T b, ArrayView<T> start, ArrayView<T> first, ArrayView<T> second, ArrayView<T> result)
    {
        var end = XMath.Min((block + 1) * size, result.IntLength);
        for (var i = block * size; i < end; i++)
            result[i] = start[i] + first[i] * a + second[i] * b;
    }
}
