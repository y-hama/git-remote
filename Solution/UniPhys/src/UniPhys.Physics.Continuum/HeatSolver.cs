using System.Numerics;
using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>1つの格子が持つ、熱の容量と通り道。</summary>
public struct HeatCell<T> where T : unmanaged, INumber<T>
{
    /// <summary>1 K 温めるのに要る熱 [J/K]。物が無ければ 0。</summary>
    public T Capacity;
    /// <summary>座標の小さい側の隣へ、温度差 1 K で流れる熱 [W/K]。</summary>
    public Vec3<T> Lower;
    /// <summary>外に面した面積 [m²]。</summary>
    public T Surface;
    /// <summary>格子の中心から表面までの熱の通りにくさ [m²·K/W]。</summary>
    public T Depth;
    /// <summary>放射率 × ステファン–ボルツマン定数。</summary>
    public T Glow;
}

/// <summary>カーネルに渡す設定。温度は、基準の温度からの差で持つ。</summary>
public struct HeatRules<T> where T : unmanaged, INumber<T>
{
    public int X, Y, Z;
    public T Base, Outside, Transfer;
}

/// <summary>
/// 固体の中の熱伝導（フーリエの法則）と、表面からの放熱。形は、格子ごとの体積と面の面積で表すので、曲面でも面積が正しい。
/// </summary>
/// <remarks>陰的な2次精度の方法（L 安定の Rosenbrock 法）で進める。刻みは、安定のためではなく、見たい変化の速さで決めてよい。</remarks>
public sealed class HeatSolver<T, TReal> : IDisposable
    where T : unmanaged, INumber<T>
    where TReal : unmanaged, IReal<T>
{
    private const int CpuBlockSize = 256, GpuBlockSize = 64, MostIterations = 2000;
    /// <summary>物の境目がある格子を、1辺で幾つに分けて数えるか。粗いと、表面の面積が足りなくなる（4つなら球で 4%、12 なら 1%）。</summary>
    private const int parts = 12;
    /// <summary>格子に物の境目があるかを、1辺で幾つおきの点で調べるか。</summary>
    private const int probes = 4;
    /// <summary>1 − 1/√2。</summary>
    private const double gamma = 0.29289321881345254;

    private readonly HeatRules<T> rules;
    private readonly double origin;
    private readonly int blockSize, blocks;
    private readonly double tolerance;
    private readonly MemoryBuffer1D<HeatCell<T>, Stride1D.Dense> cells;
    private readonly MemoryBuffer1D<T, Stride1D.Dense> warmth, trial, first, second, diagonal, residual, direction, image, sums;
    private readonly double[] capacity;

    private readonly Action<Index1D, int, HeatRules<T>, T, T, ArrayView<HeatCell<T>>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>> flow;
    private readonly Action<Index1D, int, HeatRules<T>, T, ArrayView<HeatCell<T>>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>> apply;
    private readonly Action<Index1D, int, T, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>> descend;
    private readonly Action<Index1D, int, T, ArrayView<T>, ArrayView<T>, ArrayView<T>> aim;
    private readonly Action<Index1D, int, T, T, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>> combine;

    /// <param name="material">その点を占める物の性質。物が無ければ null。</param>
    /// <param name="temperature">時刻0の温度 [K]。</param>
    /// <param name="tolerance">連立方程式を解く時に許す、残りの割合。</param>
    public HeatSolver(Accelerator accelerator, HeatGrid grid, Func<Vector3D, HeatMaterial?> material, Func<Vector3D, double> temperature, HeatSurroundings outside, double tolerance = 1e-5)
    {
        Grid = grid;
        this.tolerance = tolerance;
        blockSize = accelerator.AcceleratorType == AcceleratorType.CPU ? CpuBlockSize : GpuBlockSize;
        blocks = (grid.Cells + blockSize - 1) / blockSize;
        var initial = new double[grid.Cells];
        Parallel.For(0, grid.Cells, i => initial[i] = temperature(grid.Center(i)));
        var made = Shape(grid, material);
        capacity = [.. made.Select(c => c.Capacity)];
        Capacity = capacity.Sum();
        // 単精度でも小さな温度差を失わないよう、平均の温度からの差で計算する。
        origin = Capacity > 0 ? initial.Select((t, i) => t * capacity[i]).Sum() / Capacity : 0;
        rules = new() { X = grid.X, Y = grid.Y, Z = grid.Z, Base = TReal.From(origin), Outside = TReal.From(outside.Temperature - origin), Transfer = TReal.From(outside.Transfer) };
        cells = accelerator.Allocate1D(Array.ConvertAll(made, c => new HeatCell<T>
        {
            Capacity = TReal.From(c.Capacity), Lower = new(TReal.From(c.Lower.X), TReal.From(c.Lower.Y), TReal.From(c.Lower.Z)),
            Surface = TReal.From(c.Surface), Depth = TReal.From(c.Depth), Glow = TReal.From(c.Glow),
        }));
        warmth = accelerator.Allocate1D(initial.Select((t, i) => capacity[i] > 0 ? TReal.From(t - origin) : T.Zero).ToArray());
        MemoryBuffer1D<T, Stride1D.Dense> Empty() => accelerator.Allocate1D(new T[grid.Cells]);
        (trial, first, second, diagonal, residual, direction, image) = (Empty(), Empty(), Empty(), Empty(), Empty(), Empty(), Empty());
        sums = accelerator.Allocate1D<T>(blocks);
        flow = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, HeatRules<T>, T, T, ArrayView<HeatCell<T>>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>>(FlowBlock);
        apply = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, HeatRules<T>, T, ArrayView<HeatCell<T>>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>>(ApplyBlock);
        descend = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, T, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>>(DescendBlock);
        aim = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, T, ArrayView<T>, ArrayView<T>, ArrayView<T>>(AimBlock);
        combine = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, T, T, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>>(CombineBlock);
    }

    public HeatGrid Grid { get; }
    public double Time { get; private set; }
    /// <summary>連立方程式を解くための繰り返しの、これまでの合計。</summary>
    public long Iterations { get; private set; }
    /// <summary>物体全体を 1 K 温めるのに要る熱 [J/K]。</summary>
    public double Capacity { get; }

    public void Step(double time)
    {
        var part = TReal.From(gamma * time);
        // (C − γΔt J) k₁ = F(u)、(C − γΔt J) k₂ = F(u + Δt k₁) − 2C k₁、u ← u + Δt (3k₁ + k₂)/2。J は u での傾き。
        flow(blocks, blockSize, rules, T.Zero, part, cells.View, warmth.View, first.View, residual.View, diagonal.View);
        Solve(part, first);
        combine(blocks, blockSize, TReal.From(time), T.Zero, warmth.View, first.View, second.View, trial.View);
        flow(blocks, blockSize, rules, TReal.From(-2), T.Zero, cells.View, trial.View, first.View, residual.View, diagonal.View);
        Solve(part, second);
        combine(blocks, blockSize, TReal.From(1.5 * time), TReal.From(0.5 * time), warmth.View, first.View, second.View, warmth.View);
        Time += time;
    }

    /// <summary>格子ごとの温度 [K]。物が無い所は NaN。</summary>
    public double[] Temperatures() => [.. warmth.GetAsArray1D().Select((w, i) => capacity[i] > 0 ? origin + TReal.ToDouble(w) : double.NaN)];

    /// <summary>基準の温度（時刻0の平均）から測った、物体が持つ熱 [J]。</summary>
    public double Heat() => warmth.GetAsArray1D().Select((w, i) => TReal.ToDouble(w) * capacity[i]).Sum();

    public double MeanTemperature() => origin + Heat() / Capacity;

    public void Dispose()
    {
        cells.Dispose();
        foreach (var b in new[] { warmth, trial, first, second, diagonal, residual, direction, image, sums })
            b.Dispose();
    }

    /// <summary>対角成分で割った共役勾配法。residual に右辺を置いて呼ぶ。</summary>
    private void Solve(T part, MemoryBuffer1D<T, Stride1D.Dense> answer)
    {
        answer.MemSetToZero();
        direction.MemSetToZero();
        aim(blocks, blockSize, T.Zero, diagonal.View, residual.View, direction.View);
        descend(blocks, blockSize, T.Zero, diagonal.View, direction.View, image.View, answer.View, residual.View, sums.View);
        var rate = Sum();
        var goal = rate * tolerance * tolerance;
        for (var n = 0; n < MostIterations && rate > goal; n++)
        {
            apply(blocks, blockSize, rules, part, cells.View, diagonal.View, direction.View, image.View, sums.View);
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
    }

    private double Sum() => sums.GetAsArray1D().Sum(TReal.ToDouble);

    /// <summary>格子ごとに、物が占める体積と、面を通る面積を数える。表面の面積は、6つの面の面積の差（閉じた面の性質）から求める。</summary>
    private static HeatCell<double>[] Shape(HeatGrid grid, Func<Vector3D, HeatMaterial?> material)
    {
        var (h, fine) = (grid.CellSize, 1.0 / parts);
        var found = new (double Room, HeatMaterial Mean, Vector3D Middle)[grid.Cells];
        // 面の開いた割合。[軸][番号] で、番号は軸の向きに1つ多い。
        var open = new[] { new double[(grid.X + 1) * grid.Y * grid.Z], new double[grid.X * (grid.Y + 1) * grid.Z], new double[grid.X * grid.Y * (grid.Z + 1)] };
        int Face(int axis, int x, int y, int z) => axis == 0 ? (z * grid.Y + y) * (grid.X + 1) + x : axis == 1 ? (z * (grid.Y + 1) + y) * grid.X + x : (z * grid.Y + y) * grid.X + x;
        Parallel.For(0, grid.Z + 1, z =>
        {
            for (var y = 0; y <= grid.Y; y++)
                for (var x = 0; x <= grid.X; x++)
                {
                    var corner = new Vector3D(x, y, z);
                    if (x < grid.X && y < grid.Y && z < grid.Z)
                    {
                        if (Uniform(corner, Vector3D.One))
                        {
                            if (material((corner + Vector3D.One * 0.5) * h) is { } only)
                                found[grid.Index(x, y, z)] = (1, only, Vector3D.One * 0.5);
                        }
                        else
                            found[grid.Index(x, y, z)] = Count(corner);
                    }
                    for (var axis = 0; axis < 3; axis++)
                    {
                        // 領域の端の面は、外に面しているので閉じておく。
                        var (along, size) = axis == 0 ? (x, grid.X) : axis == 1 ? (y, grid.Y) : (z, grid.Z);
                        if (along == 0 || along == size || axis != 0 && x == grid.X || axis != 1 && y == grid.Y || axis != 2 && z == grid.Z)
                            continue;
                        var across = axis == 0 ? new Vector3D(0, 1, 1) : axis == 1 ? new Vector3D(1, 0, 1) : new Vector3D(1, 1, 0);
                        if (Uniform(corner, across))
                        {
                            open[axis][Face(axis, x, y, z)] = material((corner + across * 0.5) * h) is null ? 0 : 1;
                            continue;
                        }
                        var n = 0;
                        for (var k = 0; k < parts * parts; k++)
                        {
                            var (u, v) = ((k % parts + 0.5) * fine, (k / parts + 0.5) * fine);
                            var p = axis == 0 ? new Vector3D(0, u, v) : axis == 1 ? new Vector3D(u, 0, v) : new Vector3D(u, v, 0);
                            n += material((corner + p) * h) is null ? 0 : 1;
                        }
                        open[axis][Face(axis, x, y, z)] = (double)n / (parts * parts);
                    }
                }
        });
        var made = new HeatCell<double>[grid.Cells];
        Parallel.For(0, grid.Cells, i =>
        {
            var (room, m, middle) = found[i];
            if (room == 0)
                return;
            var (x, y, z) = (i % grid.X, i / grid.X % grid.Y, i / (grid.X * grid.Y));
            // 隣との間は、それぞれの物の真ん中から境の面まで進む。欠けた格子では、真ん中が格子の中心からずれる。
            double Path(int axis, int other)
            {
                var (area, next) = (open[axis][Face(axis, x, y, z)], found[Math.Max(other, 0)]);
                return area > 0 && next.Room > 0 && m.Conductivity > 0 && next.Mean.Conductivity > 0 ? area * h / (Along(middle, axis) / m.Conductivity + (1 - Along(next.Middle, axis)) / next.Mean.Conductivity) : 0;
            }
            var side = new Vector3D(
                open[0][Face(0, x + 1, y, z)] - open[0][Face(0, x, y, z)],
                open[1][Face(1, x, y + 1, z)] - open[1][Face(1, x, y, z)],
                open[2][Face(2, x, y, z + 1)] - open[2][Face(2, x, y, z)]).Length * h * h;
            made[i] = new()
            {
                Capacity = m.Density * m.Capacity * room * h * h * h,
                Lower = new(Path(0, i - 1), Path(1, i - grid.X), Path(2, i - grid.X * grid.Y)),
                Surface = side,
                // 表面から格子の中の物の真ん中まで。
                Depth = side > 0 && m.Conductivity > 0 ? room * h * h * h / (2 * side) / m.Conductivity : 0,
                Glow = m.Emissivity * HeatMaterial.Radiation,
            };
        });
        return made;

        // corner から span の範囲が、すべて同じ物か。
        bool Uniform(Vector3D corner, Vector3D span)
        {
            var kind = material(corner * h);
            for (var k = 1; k < (probes + 1) * (probes + 1) * (probes + 1); k++)
            {
                var (a, b, c) = (k % (probes + 1), k / (probes + 1) % (probes + 1), k / ((probes + 1) * (probes + 1)));
                if (span.X == 0 && a > 0 || span.Y == 0 && b > 0 || span.Z == 0 && c > 0)
                    continue;
                if (material((corner + new Vector3D(a, b, c) * (1.0 / probes)) * h) != kind)
                    return false;
            }
            return true;
        }

        (double Room, HeatMaterial Mean, Vector3D Middle) Count(Vector3D corner)
        {
            var (n, density, conductivity, capacity, emissivity, middle) = (0, 0.0, 0.0, 0.0, 0.0, Vector3D.Zero);
            for (var k = 0; k < parts * parts * parts; k++)
            {
                var at = new Vector3D(k % parts + 0.5, k / parts % parts + 0.5, k / (parts * parts) + 0.5) * fine;
                if (material((corner + at) * h) is not { } m)
                    continue;
                n++;
                middle += at;
                density += m.Density;
                conductivity += m.Conductivity;
                capacity += m.Density * m.Capacity;
                emissivity += m.Emissivity;
            }
            return n == 0 ? default : ((double)n / (parts * parts * parts), new(density / n, conductivity / n, capacity / density, emissivity / n), middle * (1.0 / n));
        }
    }

    /// <summary>格子に流れ込む熱 [W] に、keep × 容量 × before を足して residual に置く。part が 0 でなければ、連立方程式の対角成分も作る。</summary>
    private static void FlowBlock(Index1D block, int size, HeatRules<T> rules, T keep, T part, ArrayView<HeatCell<T>> cells, ArrayView<T> warmth, ArrayView<T> before, ArrayView<T> residual, ArrayView<T> diagonal)
    {
        var end = XMath.Min((block + 1) * size, cells.IntLength);
        for (var i = block * size; i < end; i++)
        {
            var c = cells[i];
            if (c.Capacity == T.Zero)
            {
                residual[i] = T.Zero;
                diagonal[i] = T.Zero;
                continue;
            }
            var own = warmth[i];
            var (x, y, z) = (i % rules.X, i / rules.X % rules.Y, i / (rules.X * rules.Y));
            var (gained, paths) = (T.Zero, T.Zero);
            for (var axis = 0; axis < 3; axis++)
            {
                var (at, most, stride) = axis == 0 ? (x, rules.X, 1) : axis == 1 ? (y, rules.Y, rules.X) : (z, rules.Z, rules.X * rules.Y);
                if (at > 0)
                {
                    var path = Along(c.Lower, axis);
                    gained += path * (warmth[i - stride] - own);
                    paths += path;
                }
                if (at < most - 1)
                {
                    var path = Along(cells[i + stride].Lower, axis);
                    gained += path * (warmth[i + stride] - own);
                    paths += path;
                }
            }
            if (c.Surface > T.Zero)
            {
                // 表面の温度は、中から来る熱と外へ出る熱がつり合う所。ニュートン法で求める。
                var (skin, slope, two) = (own, T.Zero, T.One + T.One);
                var far = rules.Base + rules.Outside;
                var lost = T.Zero;
                for (var n = 0; n < 4; n++)
                {
                    var hot = rules.Base + skin;
                    slope = rules.Transfer + c.Glow * two * two * hot * hot * hot;
                    lost = rules.Transfer * (skin - rules.Outside) + c.Glow * (skin - rules.Outside) * (hot + far) * (hot * hot + far * far);
                    skin -= (skin - own + c.Depth * lost) / (T.One + c.Depth * slope);
                }
                gained -= lost * c.Surface;
                paths += slope / (T.One + c.Depth * slope) * c.Surface;
            }
            residual[i] = gained + keep * c.Capacity * before[i];
            if (part > T.Zero)
                diagonal[i] = c.Capacity + part * paths;
        }
    }

    private static double Along(Vector3D v, int axis) => axis == 0 ? v.X : axis == 1 ? v.Y : v.Z;
    private static T Along(Vec3<T> v, int axis) => axis == 0 ? v.X : axis == 1 ? v.Y : v.Z;

    /// <summary>image = (C − γΔt J) direction。</summary>
    private static void ApplyBlock(Index1D block, int size, HeatRules<T> rules, T part, ArrayView<HeatCell<T>> cells, ArrayView<T> diagonal, ArrayView<T> direction, ArrayView<T> image, ArrayView<T> sums)
    {
        var (end, sum) = (XMath.Min((block + 1) * size, cells.IntLength), T.Zero);
        for (var i = block * size; i < end; i++)
        {
            var c = cells[i];
            if (c.Capacity == T.Zero)
            {
                image[i] = T.Zero;
                continue;
            }
            var (x, y, z) = (i % rules.X, i / rules.X % rules.Y, i / (rules.X * rules.Y));
            var near = T.Zero;
            for (var axis = 0; axis < 3; axis++)
            {
                var (at, most, stride) = axis == 0 ? (x, rules.X, 1) : axis == 1 ? (y, rules.Y, rules.X) : (z, rules.Z, rules.X * rules.Y);
                if (at > 0)
                    near += Along(c.Lower, axis) * direction[i - stride];
                if (at < most - 1)
                    near += Along(cells[i + stride].Lower, axis) * direction[i + stride];
            }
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
            if (diagonal[i] == T.Zero)
                continue;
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
            direction[i] = diagonal[i] == T.Zero ? T.Zero : residual[i] / diagonal[i] + direction[i] * keep;
    }

    private static void CombineBlock(Index1D block, int size, T a, T b, ArrayView<T> start, ArrayView<T> first, ArrayView<T> second, ArrayView<T> result)
    {
        var end = XMath.Min((block + 1) * size, result.IntLength);
        for (var i = block * size; i < end; i++)
            result[i] = start[i] + first[i] * a + second[i] * b;
    }
}
