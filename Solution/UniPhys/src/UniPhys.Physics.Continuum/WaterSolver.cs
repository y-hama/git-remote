using System.Numerics;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>1つの格子が持つ量。水の密度と格子の体積を1とする。</summary>
public struct WaterState<T> where T : unmanaged, INumber<T>
{
    /// <summary>格子の中の水の質量。満ちていれば 1、水が無ければ 0。</summary>
    public T Mass;
    public Vec3<T> Momentum;
}

/// <summary>格子の中の水の速度と、水面の位置（意味は GprCell と同じ）。</summary>
public struct WaterCell<T> where T : unmanaged, INumber<T>
{
    public T Mass;
    public Vec3<T> Velocity;
    /// <summary>水面の外向きの法線。成分の絶対値の和を1とする。水面でない格子では 0。</summary>
    public Vec3<T> Facing;
    public T Cut;
}

public struct WaterRules<T> where T : unmanaged, INumber<T>
{
    public int X, Y, Z;
    public FluidEdge EdgeX, EdgeY, EdgeZ;
    public T Viscosity;
    public Vec3<T> Acceleration;

    public readonly int Index(int x, int y, int z) => (z * Y + y) * X + x;
    public readonly int Size(int axis) => axis == 0 ? X : axis == 1 ? Y : Z;
    public readonly FluidEdge Edge(int axis) => axis == 0 ? EdgeX : axis == 1 ? EdgeY : EdgeZ;
    /// <summary>1格子だけで反対側とつながり、何も変化しない方向か。</summary>
    public readonly bool IsFlat(int axis) => Size(axis) == 1 && Edge(axis) == FluidEdge.Periodic;
}

/// <summary>
/// 音速→∞の極限の GPR 流体（縮まない流体）と、真空に面した自由表面を解く。
/// </summary>
/// <remarks>
/// 質量と運動量は、GprSolver と同じく格子の中の平面で表した水面に従って、1方向ずつ動かす。
/// 圧力は状態方程式からではなく、「水が縮まない」という条件から求める。音の速さに時間刻みを縛られないため、流れの速さで刻みが決まる。
/// </remarks>
public sealed class WaterSolver<T, TReal> : IFluidSolver where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
{
    // 呼び出しと合計の単位。CPU では呼び出しの手間が大きいため、多くの格子をまとめる。
    private const int CpuBlockSize = 256, GpuBlockSize = 32;
    /// <summary>1ステップに水が進む距離の上限。格子の幅を1とする。</summary>
    private const double Courant = 0.3;
    private const int MostIterations = 1000;
    private readonly int blockSize, blocks;
    private readonly FluidGrid grid;
    private readonly ContinuumUnits units;
    private readonly double tolerance, viscosity, acceleration;
    private readonly WaterRules<T> rules;
    private readonly MemoryBuffer1D<WaterCell<T>, Stride1D.Dense> cells;
    private readonly MemoryBuffer1D<Vec3<T>, Stride1D.Dense> faces, velocity;
    /// <summary>格子の水の加速度（重力、圧力、粘性の和）。水の無い格子には、近くの水の値を入れる。</summary>
    private readonly MemoryBuffer1D<Vec3<T>, Stride1D.Dense> change, nearby;
    private readonly MemoryBuffer1D<WaterState<T>, Stride1D.Dense> start;
    private readonly MemoryBuffer1D<T, Stride1D.Dense> pressure, residual, direction, image, sums;
    private readonly Action<Index1D, int, WaterRules<T>, ArrayView<WaterState<T>>, ArrayView<WaterCell<T>>> shape;
    private readonly Action<Index1D, int, WaterRules<T>, ArrayView<WaterCell<T>>, ArrayView<WaterState<T>>> begin;
    private readonly Action<Index1D, int, WaterRules<T>, int, int, T, ArrayView<WaterCell<T>>, ArrayView<Vec3<T>>, ArrayView<WaterState<T>>, ArrayView<WaterState<T>>, ArrayView<WaterState<T>>> advect;
    private readonly Action<Index1D, int, WaterRules<T>, T, ArrayView<WaterCell<T>>, ArrayView<Vec3<T>>> rub;
    private readonly Action<Index1D, int, WaterRules<T>, T, T, ArrayView<WaterCell<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<T>> predict;
    private readonly Action<Index1D, int, WaterRules<T>, T, ArrayView<WaterCell<T>>, ArrayView<Vec3<T>>, ArrayView<T>, ArrayView<T>> prepare;
    private readonly Action<Index1D, int, WaterRules<T>, ArrayView<WaterCell<T>>, ArrayView<T>, ArrayView<T>, ArrayView<T>> apply;
    private readonly Action<Index1D, int, WaterRules<T>, T, ArrayView<WaterCell<T>>, ArrayView<T>, ArrayView<T>> aim;
    private readonly Action<Index1D, int, T, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>> descend;
    private readonly Action<Index1D, int, WaterRules<T>, ArrayView<WaterCell<T>>, ArrayView<T>, ArrayView<T>> measure;
    private readonly Action<Index1D, int, WaterRules<T>, T, ArrayView<WaterCell<T>>, ArrayView<T>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<WaterState<T>>> correct;
    private readonly Action<Index1D, int, WaterRules<T>, ArrayView<Vec3<T>>, ArrayView<T>> fastest;
    private readonly Action<Index1D, int, ArrayView<T>, ArrayView<T>> gather;
    private readonly Action<Index1D, int, T, ArrayView<Vec3<T>>, ArrayView<WaterState<T>>> lean;
    private readonly Action<Index1D, int, WaterRules<T>, T, ArrayView<WaterState<T>>, ArrayView<WaterCell<T>>, ArrayView<Vec3<T>>> note;
    private readonly Action<Index1D, int, WaterRules<T>, ArrayView<WaterState<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>> spread;
    private readonly Action<Index1D, int, T, ArrayView<T>> shift;
    /// <summary>領域が水で満ちていて、水面が無いか。</summary>
    private readonly bool isFull;
    private MemoryBuffer1D<WaterState<T>, Stride1D.Dense> state, next;
    private double lastStep;
    /// <summary>速度の時刻と、その直前の変化のうち、今の時刻までの分の割合。</summary>
    private double velocityTime, share;

    /// <param name="fill">時刻0に、格子の体積のうち水が占める割合。引数は格子の中心。</param>
    /// <param name="velocity">時刻0の速度。</param>
    /// <param name="tolerance">縮まない条件を満たすまで繰り返す時の、許す誤差。1ステップで生じる体積の変化の割合で表す。</param>
    public WaterSolver(Accelerator accelerator, FluidGrid grid, FluidMaterial material, Func<Vector3D, double> fill, Func<Vector3D, Vector3D> velocity, Vector3D acceleration = default, double tolerance = 1e-5)
    {
        this.grid = grid;
        this.tolerance = tolerance;
        blockSize = accelerator.AcceleratorType == AcceleratorType.CPU ? CpuBlockSize : GpuBlockSize;
        blocks = (grid.Cells + blockSize - 1) / blockSize;
        var initial = Enumerable.Range(0, grid.Cells).Select(i => (Fill: fill(grid.Center(i)), Velocity: velocity(grid.Center(i)))).ToArray();
        // 速さの単位は、水が領域の高さを落ちる速さか、初めの速さ。
        var height = Math.Max(grid.X, Math.Max(grid.Y, grid.Z)) * grid.CellSize;
        var speed = Math.Max(Math.Sqrt(acceleration.Length * height), initial.Max(p => p.Velocity.Length));
        units = new(grid.CellSize, speed > 0 ? speed : 1, material.Density);
        viscosity = material.Viscosity / (units.Stress * units.Time);
        this.acceleration = (acceleration * (units.Time / units.Speed)).Length;
        rules = new()
        {
            X = grid.X, Y = grid.Y, Z = grid.Z, EdgeX = grid.EdgeX, EdgeY = grid.EdgeY, EdgeZ = grid.EdgeZ,
            Viscosity = TReal.From(viscosity), Acceleration = ToReal(acceleration * (units.Time / units.Speed)),
        };
        state = accelerator.Allocate1D([.. initial.Select(p => new WaterState<T> { Mass = TReal.From(p.Fill), Momentum = ToReal(p.Velocity * (p.Fill / units.Speed)) })]);
        next = accelerator.Allocate1D<WaterState<T>>(grid.Cells);
        start = accelerator.Allocate1D<WaterState<T>>(grid.Cells);
        cells = accelerator.Allocate1D<WaterCell<T>>(grid.Cells);
        faces = accelerator.Allocate1D<Vec3<T>>(grid.Cells);
        this.velocity = accelerator.Allocate1D<Vec3<T>>(grid.Cells);
        change = accelerator.Allocate1D(new Vec3<T>[grid.Cells]);
        nearby = accelerator.Allocate1D(new Vec3<T>[grid.Cells]);
        pressure = accelerator.Allocate1D(new T[grid.Cells]);
        residual = accelerator.Allocate1D<T>(grid.Cells);
        direction = accelerator.Allocate1D<T>(grid.Cells);
        image = accelerator.Allocate1D<T>(grid.Cells);
        sums = accelerator.Allocate1D<T>(blocks);
        shape = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, WaterRules<T>, ArrayView<WaterState<T>>, ArrayView<WaterCell<T>>>(ShapeBlock);
        begin = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, WaterRules<T>, ArrayView<WaterCell<T>>, ArrayView<WaterState<T>>>(BeginBlock);
        advect = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, WaterRules<T>, int, int, T, ArrayView<WaterCell<T>>, ArrayView<Vec3<T>>, ArrayView<WaterState<T>>, ArrayView<WaterState<T>>, ArrayView<WaterState<T>>>(AdvectBlock);
        rub = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, WaterRules<T>, T, ArrayView<WaterCell<T>>, ArrayView<Vec3<T>>>(RubBlock);
        predict = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, WaterRules<T>, T, T, ArrayView<WaterCell<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<T>>(PredictBlock);
        prepare = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, WaterRules<T>, T, ArrayView<WaterCell<T>>, ArrayView<Vec3<T>>, ArrayView<T>, ArrayView<T>>(PrepareBlock);
        apply = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, WaterRules<T>, ArrayView<WaterCell<T>>, ArrayView<T>, ArrayView<T>, ArrayView<T>>(ApplyBlock);
        aim = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, WaterRules<T>, T, ArrayView<WaterCell<T>>, ArrayView<T>, ArrayView<T>>(AimBlock);
        descend = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, T, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>>(DescendBlock);
        measure = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, WaterRules<T>, ArrayView<WaterCell<T>>, ArrayView<T>, ArrayView<T>>(MeasureBlock);
        correct = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, WaterRules<T>, T, ArrayView<WaterCell<T>>, ArrayView<T>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<WaterState<T>>>(CorrectBlock);
        fastest = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, WaterRules<T>, ArrayView<Vec3<T>>, ArrayView<T>>(FastestBlock);
        lean = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, T, ArrayView<Vec3<T>>, ArrayView<WaterState<T>>>(LeanBlock);
        note = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, WaterRules<T>, T, ArrayView<WaterState<T>>, ArrayView<WaterCell<T>>, ArrayView<Vec3<T>>>(NoteBlock);
        spread = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, WaterRules<T>, ArrayView<WaterState<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>>(SpreadBlock);
        gather = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, ArrayView<T>, ArrayView<T>>(GatherBlock);
        shift = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, T, ArrayView<T>>(ShiftBlock);
        isFull = initial.Sum(p => p.Fill) > grid.Cells * (1 - 1e-6);
        // 初めの速度から、縮まない条件を満たす面の速度を作る。
        shape(blocks, blockSize, rules, state.View, cells.View);
        Project(0, 1);
        TimeStep = Next() * units.Time;
        Kick(TimeStep);
    }

    /// <summary>次の1ステップの長さ。水の速さに合わせて毎回変わる。</summary>
    public double TimeStep { get; private set; }
    public double Time { get; private set; }
    public long Steps { get; private set; }
    /// <summary>圧力を求めるための繰り返しの、これまでの合計。</summary>
    public long Iterations { get; private set; }

    public void Step(int count = 1)
    {
        for (var n = 0; n < count; n++)
            Step(TimeStep);
    }

    /// <summary>時刻 time まで進める。最後のステップを縮めて、時刻をちょうど合わせる。</summary>
    public void RunUntil(double time)
    {
        while (time - Time > 1e-9 * TimeStep)
            Step(Math.Min(TimeStep, time - Time));
    }

    private void Step(double seconds)
    {
        var dt = seconds / units.Time;
        // 動かす間も圧力は働き続ける。半ステップ分を先に加えて動かし、動かした後に引くと、渦が余分に弱まらない。
        lean(blocks, blockSize, TReal.From(dt / 2), nearby.View, state.View);
        shape(blocks, blockSize, rules, state.View, cells.View);
        begin(blocks, blockSize, rules, cells.View, start.View);
        var first = 1;
        for (var k = 0; k < 3; k++)
        {
            var axis = Steps % 2 == 0 ? k : 2 - k;
            if (rules.IsFlat(axis))
                continue;
            advect(blocks, blockSize, rules, axis, first, TReal.From(dt), cells.View, faces.View, start.View, state.View, next.View);
            (state, next) = (next, state);
            shape(blocks, blockSize, rules, state.View, cells.View);
            first = 0;
        }
        lean(blocks, blockSize, TReal.From(-dt / 2), nearby.View, state.View);
        shape(blocks, blockSize, rules, state.View, cells.View);
        Time += seconds;
        Steps++;
        TimeStep = Next() * units.Time;
        Kick(seconds);
    }

    /// <summary>速度を、次のステップの中間の時刻まで進める。位置と速度を半ステップずらして交互に進めると、時間について2次の精度になる（かえる跳び法）。</summary>
    /// <param name="last">終えたばかりのステップの長さ。</param>
    private void Kick(double last)
    {
        var lead = TimeStep / 2;
        var span = Math.Max(Time + lead - velocityTime, 0);
        velocityTime = Time + lead;
        share = span > 0 ? 1 - lead / span : 0;
        Project(span / units.Time, last / units.Time);
        if (span <= 0)
            return;
        note(blocks, blockSize, rules, TReal.From(units.Time / span), state.View, cells.View, change.View);
        spread(blocks, blockSize, rules, state.View, change.View, nearby.View);
    }

    /// <summary>重力と粘性を force の間だけ加え、水が縮まないように圧力で速度を直す。</summary>
    private void Project(double force, double dt)
    {
        rub(blocks, blockSize, rules, TReal.From(force), cells.View, velocity.View);
        // 圧力の初めの見積もりには、前のステップの値を、刻みの違いに合わせて使う。
        predict(blocks, blockSize, rules, TReal.From(force), TReal.From(lastStep > 0 ? force / lastStep : 0), cells.View, velocity.View, faces.View, pressure.View);
        prepare(blocks, blockSize, rules, TReal.From(1 / dt), cells.View, faces.View, pressure.View, residual.View);
        lastStep = force;
        Solve(tolerance / dt);
        correct(blocks, blockSize, rules, TReal.From(force), cells.View, pressure.View, velocity.View, faces.View, state.View);
    }

    /// <summary>圧力の連立1次方程式を、前処理つきの共役勾配法で解く。</summary>
    private void Solve(double limit)
    {
        if (isFull)
        {
            // 水面が無いと圧力は差しか決まらず、押し出す先も無い。丸めで残る、体積の変化の合計を除いてから解く。
            gather(blocks, blockSize, residual.View, sums.View);
            shift(blocks, blockSize, TReal.From(-Sum() / grid.Cells), residual.View);
        }
        // residual には、圧力の初めの見積もりでの残りが入っている。
        measure(blocks, blockSize, rules, cells.View, residual.View, sums.View);
        var rate = Sum();
        aim(blocks, blockSize, rules, T.Zero, cells.View, residual.View, direction.View);
        var goal = limit * limit * grid.Cells / 6;
        for (var i = 0; i < MostIterations && rate > goal; i++)
        {
            apply(blocks, blockSize, rules, cells.View, direction.View, image.View, sums.View);
            var curve = Sum();
            // 丸めの範囲まで解けた。
            if (!(curve > 0))
                break;
            descend(blocks, blockSize, TReal.From(rate / curve), direction.View, image.View, pressure.View, residual.View);
            measure(blocks, blockSize, rules, cells.View, residual.View, sums.View);
            var now = Sum();
            aim(blocks, blockSize, rules, TReal.From(now / rate), cells.View, residual.View, direction.View);
            rate = now;
            Iterations++;
        }
    }

    private double Sum() => sums.GetAsArray1D().Sum(TReal.ToDouble);

    /// <summary>次のステップの長さ（無次元）。</summary>
    private double Next()
    {
        fastest(blocks, blockSize, rules, faces.View, sums.View);
        var speed = sums.GetAsArray1D().Max(TReal.ToDouble);
        // 止まった水が重力で動き始める時も、1ステップに進む距離を抑える。
        var step = Courant / Math.Max(speed + Math.Sqrt(acceleration * Courant), 1e-3);
        return viscosity > 0 ? Math.Min(step, 0.1 / viscosity) : step;
    }

    /// <summary>格子ごとの状態。密度は、水が占める割合 × 水の密度。</summary>
    public FluidPoint[] Read()
    {
        var (values, before, p) = (state.GetAsArray1D(), cells.GetAsArray1D(), pressure.GetAsArray1D());
        // 速度は次のステップの中間まで進めてあるので、直前の値との間で今の時刻の値を求める。
        Vector3D Velocity(int i)
        {
            if (values[i].Mass <= T.Zero)
                return Vector3D.Zero;
            var (old, now) = (ToVector(before[i].Velocity), ToVector(values[i].Momentum) * (1 / TReal.ToDouble(values[i].Mass)));
            return (old + (now - old) * share) * units.Speed;
        }
        return [.. values.Select((q, i) => new FluidPoint(TReal.ToDouble(q.Mass) * units.Density, lastStep > 0 ? TReal.ToDouble(p[i]) / lastStep * units.Stress : 0, Velocity(i)))];
    }

    public IEnumerable<MaterialSample> Samples() => Read().Select((p, i) => (p, i)).Where(x => x.p.Density > 0).Select(x =>
        new MaterialSample(0, x.p.Density * Math.Pow(grid.CellSize, 3), x.p.Density / units.Density * Math.Pow(grid.CellSize, 3), grid.Center(x.i), x.p.Velocity));

    public ConservedTotals[] Totals()
    {
        var sum = new ConservedTotals();
        foreach (var s in Samples())
            sum += new ConservedTotals(s.Mass, s.Velocity * s.Mass, Vector3D.Cross(s.Position, s.Velocity) * s.Mass, Vector3D.Dot(s.Velocity, s.Velocity) * s.Mass / 2, 0);
        return [sum];
    }

    public void Dispose()
    {
        foreach (var buffer in new IDisposable[] { state, next, start, cells, faces, velocity, change, nearby, pressure, residual, direction, image, sums })
            buffer.Dispose();
    }

    private static Vec3<T> ToReal(Vector3D v) => new(TReal.From(v.X), TReal.From(v.Y), TReal.From(v.Z));
    private static Vector3D ToVector(Vec3<T> v) => new(TReal.ToDouble(v.X), TReal.ToDouble(v.Y), TReal.ToDouble(v.Z));

    // ---- 水面 ----

    private static void ShapeBlock(Index1D block, int size, WaterRules<T> rules, ArrayView<WaterState<T>> states, ArrayView<WaterCell<T>> cells)
    {
        var end = IntrinsicMath.Min((block + 1) * size, cells.IntLength);
        for (var i = block * size; i < end; i++)
            cells[i] = Shape(states[i], Facing(states, rules, i));
    }

    private static WaterCell<T> Shape(WaterState<T> q, Vec3<T> n)
    {
        if (q.Mass <= T.Zero)
            return new();
        var cut = Vec3<T>.Dot(n, n) == T.Zero ? T.Zero : Plane.Cut<T, TReal>(T.Abs(n.X), T.Abs(n.Y), T.Abs(n.Z), q.Mass);
        return new() { Mass = q.Mass, Velocity = q.Momentum * (T.One / q.Mass), Facing = n, Cut = cut };
    }

    /// <summary>水面の向き。周りの27格子が占める割合の勾配と、列の高さの傾きから求める（GprSolver と同じ）。</summary>
    private static Vec3<T> Facing(ArrayView<WaterState<T>> states, WaterRules<T> rules, int i)
    {
        var mass = states[i].Mass;
        if (mass <= T.Zero || mass >= T.One)
            return new();
        int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
        var n = new Vec3<T>();
        for (var k = 0; k < 27; k++)
        {
            int dx = k % 3 - 1, dy = k / 3 % 3 - 1, dz = k / 9 - 1;
            var weight = Fill(states, rules, x + dx, y + dy, z + dz) * TReal.From((dx == 0 ? 2 : 1) * (dy == 0 ? 2 : 1) * (dz == 0 ? 2 : 1) / 32.0);
            n += new Vec3<T>(TReal.From(-dx), TReal.From(-dy), TReal.From(-dz)) * weight;
        }
        var size = T.Abs(n.X) + T.Abs(n.Y) + T.Abs(n.Z);
        if (size < (mass > TReal.From(0.5) ? TReal.From(1e-2) : TReal.From(1e-20)))
            return new();
        n = Leveled(states, rules, x, y, z, n);
        return n * (T.One / (T.Abs(n.X) + T.Abs(n.Y) + T.Abs(n.Z)));
    }

    private static Vec3<T> Leveled(ArrayView<WaterState<T>> states, WaterRules<T> rules, int x, int y, int z, Vec3<T> n)
    {
        T ax = T.Abs(n.X), ay = T.Abs(n.Y), az = T.Abs(n.Z);
        var axis = ax >= ay && ax >= az ? 0 : ay >= az ? 1 : 2;
        var up = Component(n, axis) > T.Zero ? 1 : -1;
        var slope = Unit(axis) * TReal.From(up);
        for (var k = 1; k <= 2; k++)
        {
            var side = (axis + k) % 3;
            var (low, high) = (Height(states, rules, x, y, z, axis, up, side, -1), Height(states, rules, x, y, z, axis, up, side, 1));
            if (low < T.Zero || high < T.Zero)
                return n;
            slope += Unit(side) * ((low - high) * TReal.From(0.5));
        }
        return slope;
    }

    /// <summary>side の方向に shift だけ離れた列で、水が占める長さ。決まらなければ −1。</summary>
    private static T Height(ArrayView<WaterState<T>> states, WaterRules<T> rules, int x, int y, int z, int axis, int up, int side, int shift)
    {
        const int reach = 3;
        var sum = T.Zero;
        for (var k = -reach; k <= reach; k++)
        {
            var step = k * up;
            var fill = Fill(states, rules, x + (side == 0 ? shift : 0) + (axis == 0 ? step : 0), y + (side == 1 ? shift : 0) + (axis == 1 ? step : 0), z + (side == 2 ? shift : 0) + (axis == 2 ? step : 0));
            if (k == -reach && fill < TReal.From(0.99) || k == reach && fill > TReal.From(0.01))
                return -T.One;
            sum += fill;
        }
        return sum;
    }

    /// <summary>水が占める割合。壁の向こうは、壁に映した格子の値とする（水面は壁に垂直に接する）。</summary>
    private static T Fill(ArrayView<WaterState<T>> states, WaterRules<T> rules, int x, int y, int z) =>
        T.Min(T.One, states[rules.Index(Mirror(x, rules.X, rules.EdgeX), Mirror(y, rules.Y, rules.EdgeY), Mirror(z, rules.Z, rules.EdgeZ))].Mass);

    private static int Mirror(int at, int size, FluidEdge edge)
    {
        if (edge == FluidEdge.Periodic)
            return (at + 4 * size) % size;
        at = at < 0 ? -1 - at : at >= size ? 2 * size - 1 - at : at;
        return IntrinsicMath.Clamp(at, 0, size - 1);
    }

    /// <summary>axis に垂直な面のうち upper の側から厚さ thickness の中にある水の量。</summary>
    private static T Passing(WaterCell<T> c, int axis, bool upper, T thickness)
    {
        if (Vec3<T>.Dot(c.Facing, c.Facing) == T.Zero)
            return c.Mass < TReal.From(0.5) ? c.Mass : c.Mass * thickness;
        var n = Component(c.Facing, axis);
        var part = thickness * Plane.Slab<T, TReal>(T.Abs(n), T.Abs(Component(c.Facing, (axis + 1) % 3)), T.Abs(Component(c.Facing, (axis + 2) % 3)), c.Cut, thickness, n > T.Zero == upper);
        return T.Min(part, c.Mass);
    }

    // ---- 移動 ----

    private static void LeanBlock(Index1D block, int size, T dt, ArrayView<Vec3<T>> change, ArrayView<WaterState<T>> states)
    {
        var end = IntrinsicMath.Min((block + 1) * size, states.IntLength);
        for (var i = block * size; i < end; i++)
            states[i].Momentum += change[i] * (states[i].Mass * dt);
    }

    /// <summary>cells の速度から states の速度への変化を、加速度に直す。</summary>
    private static void NoteBlock(Index1D block, int size, WaterRules<T> rules, T rate, ArrayView<WaterState<T>> states, ArrayView<WaterCell<T>> cells, ArrayView<Vec3<T>> change)
    {
        var end = IntrinsicMath.Min((block + 1) * size, states.IntLength);
        for (var i = block * size; i < end; i++)
            change[i] = states[i].Mass > T.Zero ? (states[i].Momentum * (T.One / states[i].Mass) - cells[i].Velocity) * rate : rules.Acceleration;
    }

    /// <summary>水の少ない格子の加速度を、周りの27格子のうち水のある格子の平均にする。</summary>
    private static void SpreadBlock(Index1D block, int size, WaterRules<T> rules, ArrayView<WaterState<T>> states, ArrayView<Vec3<T>> change, ArrayView<Vec3<T>> to)
    {
        var end = IntrinsicMath.Min((block + 1) * size, states.IntLength);
        for (var i = block * size; i < end; i++)
        {
            to[i] = change[i];
            if (states[i].Mass >= TReal.From(0.5))
                continue;
            int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
            var (sum, count) = (new Vec3<T>(), 0);
            for (var k = 0; k < 27; k++)
            {
                var at = rules.Index(Mirror(x + k % 3 - 1, rules.X, rules.EdgeX), Mirror(y + k / 3 % 3 - 1, rules.Y, rules.EdgeY), Mirror(z + k / 9 - 1, rules.Z, rules.EdgeZ));
                if (states[at].Mass < TReal.From(0.5))
                    continue;
                sum += change[at];
                count++;
            }
            if (count > 0)
                to[i] = sum * (T.One / TReal.From(count));
        }
    }

    private static void BeginBlock(Index1D block, int size, WaterRules<T> rules, ArrayView<WaterCell<T>> cells, ArrayView<WaterState<T>> start)
    {
        var end = IntrinsicMath.Min((block + 1) * size, cells.IntLength);
        for (var i = block * size; i < end; i++)
            start[i] = IsWet(cells[i]) ? new() { Mass = T.One, Momentum = cells[i].Velocity } : new WaterState<T>();
    }

    private static void AdvectBlock(Index1D block, int size, WaterRules<T> rules, int axis, int first, T dt, ArrayView<WaterCell<T>> cells, ArrayView<Vec3<T>> faces, ArrayView<WaterState<T>> start, ArrayView<WaterState<T>> from, ArrayView<WaterState<T>> to)
    {
        var end = IntrinsicMath.Min((block + 1) * size, cells.IntLength);
        for (var i = block * size; i < end; i++)
            AdvectKernel(i, rules, axis, first, dt, cells, faces, start, from, to);
    }

    /// <summary>水を axis の方向に動かす。</summary>
    /// <remarks>
    /// 1方向だけを見ると、流れは格子の中で縮んだり伸びたりする。その分を先に補っておくと、3方向を終えた時に、満ちた格子はちょうど満ちたままになる
    /// （Weymouth と Yue の方法）。補った分の和は速度の発散なので、最初の方向で差し引けば、質量も運動量も変わらない。
    /// </remarks>
    private static void AdvectKernel(int i, WaterRules<T> rules, int axis, int first, T dt, ArrayView<WaterCell<T>> cells, ArrayView<Vec3<T>> faces, ArrayView<WaterState<T>> start, ArrayView<WaterState<T>> from, ArrayView<WaterState<T>> to)
    {
        int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
        var widen = (FaceSpeed(faces, rules, x, y, z, axis, 1) - FaceSpeed(faces, rules, x, y, z, axis, 0)) * dt;
        if (first == 1)
            widen -= Divergence(faces, rules, x, y, z) * dt;
        var q = Added(Added(from[i], start[i], widen), Crossing(cells, faces, rules, x, y, z, axis, 0, dt), T.One);
        q = Added(q, Crossing(cells, faces, rules, x, y, z, axis, 1, dt), -T.One);
        // 水が抜けた後に残る、丸め程度の質量は捨てる。
        to[i] = q.Mass > TReal.From(1e-6) ? q : new WaterState<T>();
    }

    private static WaterState<T> Added(WaterState<T> q, WaterState<T> other, T scale) => new() { Mass = q.Mass + other.Mass * scale, Momentum = q.Momentum + other.Momentum * scale };

    /// <summary>下側（side = 0）か上側（side = 1）の面を、1ステップで上向きに通る水。</summary>
    private static WaterState<T> Crossing(ArrayView<WaterCell<T>> cells, ArrayView<Vec3<T>> faces, WaterRules<T> rules, int x, int y, int z, int axis, int side, T dt)
    {
        var speed = FaceSpeed(faces, rules, x, y, z, axis, side);
        if (speed == T.Zero)
            return new();
        var up = speed > T.Zero;
        var source = up ? side - 1 : side;
        var thickness = T.Abs(speed) * dt;
        var c = cells[Neighbor(rules, x, y, z, axis, source)];
        if (c.Mass <= T.Zero)
            return new();
        var shift = (T.One - thickness) * TReal.From(up ? 0.5 : -0.5);
        var (below, above) = (Neighbor(rules, x, y, z, axis, source - 1), Neighbor(rules, x, y, z, axis, source + 1));
        var mass = Passing(c, axis, up, thickness) * TReal.From(up ? 1 : -1);
        var v = below < 0 || above < 0 ? c.Velocity : Extrapolate(cells[below], c, cells[above], shift);
        return new() { Mass = mass, Momentum = v * mass };
    }

    /// <summary>格子 c の中心から shift だけ離れた位置の速度。隣に水がほとんど無ければ、中心の値を使う。</summary>
    private static Vec3<T> Extrapolate(WaterCell<T> a, WaterCell<T> c, WaterCell<T> b, T shift)
    {
        if (!IsWet(a) || !IsWet(b))
            return c.Velocity;
        // 縮まない流れに衝撃波は無いので、傾きに制限を掛けない。掛けると、渦の山が削れて余分に弱まる。
        return c.Velocity + (b.Velocity - a.Velocity) * (shift * TReal.From(0.5));
    }

    // ---- 粘性と重力 ----

    private static void RubBlock(Index1D block, int size, WaterRules<T> rules, T dt, ArrayView<WaterCell<T>> cells, ArrayView<Vec3<T>> velocity)
    {
        var end = IntrinsicMath.Min((block + 1) * size, cells.IntLength);
        for (var i = block * size; i < end; i++)
        {
            var sum = new Vec3<T>();
            var c = cells[i];
            if (c.Mass > T.Zero && rules.Viscosity > T.Zero)
            {
                int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
                for (var k = 0; k < 6; k++)
                {
                    var axis = k / 2;
                    if (rules.IsFlat(axis))
                        continue;
                    var at = Neighbor(rules, x, y, z, axis, k % 2 * 2 - 1);
                    // 壁までの距離は、隣の格子の半分。水面には力がかからない。
                    sum += at < 0 ? c.Velocity * TReal.From(-2) : Rubbed(c, cells[at]);
                }
            }
            velocity[i] = c.Velocity + sum * (rules.Viscosity * dt);
        }
    }

    private static Vec3<T> Rubbed(WaterCell<T> c, WaterCell<T> other) => (other.Velocity - c.Velocity) * (T.Min(c.Mass, other.Mass) / c.Mass);

    private static void PredictBlock(Index1D block, int size, WaterRules<T> rules, T dt, T scale, ArrayView<WaterCell<T>> cells, ArrayView<Vec3<T>> velocity, ArrayView<Vec3<T>> faces, ArrayView<T> p)
    {
        var end = IntrinsicMath.Min((block + 1) * size, cells.IntLength);
        for (var i = block * size; i < end; i++)
        {
            int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
            var f = new Vec3<T>();
            for (var axis = 0; axis < 3; axis++)
            {
                var at = Neighbor(rules, x, y, z, axis, -1);
                if (at < 0)
                    continue;
                var (m, n) = (cells[i].Mass, cells[at].Mass);
                if (m + n > T.Zero)
                    f += Unit(axis) * ((Component(velocity[i], axis) * m + Component(velocity[at], axis) * n) / (m + n) + Component(rules.Acceleration, axis) * dt);
            }
            faces[i] = f;
            p[i] = IsWet(cells[i]) ? p[i] * scale : T.Zero;
        }
    }

    // ---- 圧力 ----

    /// <summary>圧力を求める格子か。水が半分以上を占め、中心が水の中にある格子とする。</summary>
    private static bool IsWet(WaterCell<T> c) => c.Mass >= TReal.From(0.5);

    /// <summary>格子 i と隣 at の間で、圧力の差が面の速度を変える強さ。at の側が水面の外なら、水面までの距離の逆数。</summary>
    private static T Grip(T mass, T other)
    {
        var half = TReal.From(0.5);
        if (mass >= half && other >= half)
            return T.One;
        return T.One / T.Max(mass + other - half, TReal.From(0.1));
    }

    /// <summary>格子 i から見た「A p」。水の外の圧力は 0。</summary>
    private static T Image(ArrayView<WaterCell<T>> cells, ArrayView<T> p, WaterRules<T> rules, int i, out T diagonal)
    {
        int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
        var (sum, own) = (T.Zero, cells[i].Mass);
        diagonal = T.Zero;
        for (var k = 0; k < 6; k++)
        {
            if (rules.IsFlat(k / 2))
                continue;
            var at = Neighbor(rules, x, y, z, k / 2, k % 2 * 2 - 1);
            if (at < 0)
                continue;
            var other = cells[at].Mass;
            var grip = Grip(own, other);
            diagonal += grip;
            if (other >= TReal.From(0.5))
                sum -= grip * p[at];
        }
        return sum + diagonal * p[i];
    }

    private static void PrepareBlock(Index1D block, int size, WaterRules<T> rules, T rate, ArrayView<WaterCell<T>> cells, ArrayView<Vec3<T>> faces, ArrayView<T> p, ArrayView<T> r)
    {
        var end = IntrinsicMath.Min((block + 1) * size, cells.IntLength);
        for (var i = block * size; i < end; i++)
        {
            if (!IsWet(cells[i]))
            {
                r[i] = T.Zero;
                continue;
            }
            int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
            // 丸めなどで格子の体積より多く入った水は、次のステップで押し出す。
            var excess = T.Max(T.Zero, cells[i].Mass - T.One) * rate * TReal.From(0.5);
            r[i] = excess - Divergence(faces, rules, x, y, z) - Image(cells, p, rules, i, out _);
        }
    }

    private static void ApplyBlock(Index1D block, int size, WaterRules<T> rules, ArrayView<WaterCell<T>> cells, ArrayView<T> d, ArrayView<T> q, ArrayView<T> sums)
    {
        var (sum, end) = (T.Zero, IntrinsicMath.Min((block + 1) * size, cells.IntLength));
        for (var i = block * size; i < end; i++)
        {
            q[i] = IsWet(cells[i]) ? Image(cells, d, rules, i, out _) : T.Zero;
            sum += q[i] * d[i];
        }
        sums[block] = sum;
    }

    private static void DescendBlock(Index1D block, int size, T step, ArrayView<T> d, ArrayView<T> q, ArrayView<T> p, ArrayView<T> r)
    {
        var end = IntrinsicMath.Min((block + 1) * size, p.IntLength);
        for (var i = block * size; i < end; i++)
        {
            p[i] += d[i] * step;
            r[i] -= q[i] * step;
        }
    }

    private static void GatherBlock(Index1D block, int size, ArrayView<T> r, ArrayView<T> sums)
    {
        var (sum, end) = (T.Zero, IntrinsicMath.Min((block + 1) * size, r.IntLength));
        for (var i = block * size; i < end; i++)
            sum += r[i];
        sums[block] = sum;
    }

    private static void ShiftBlock(Index1D block, int size, T by, ArrayView<T> r)
    {
        var end = IntrinsicMath.Min((block + 1) * size, r.IntLength);
        for (var i = block * size; i < end; i++)
            r[i] += by;
    }

    private static T Preconditioned(ArrayView<WaterCell<T>> cells, ArrayView<T> r, WaterRules<T> rules, int i)
    {
        if (!IsWet(cells[i]))
            return T.Zero;
        Image(cells, r, rules, i, out var diagonal);
        return diagonal > T.Zero ? r[i] / diagonal : T.Zero;
    }

    private static void MeasureBlock(Index1D block, int size, WaterRules<T> rules, ArrayView<WaterCell<T>> cells, ArrayView<T> r, ArrayView<T> sums)
    {
        var (sum, end) = (T.Zero, IntrinsicMath.Min((block + 1) * size, cells.IntLength));
        for (var i = block * size; i < end; i++)
            sum += r[i] * Preconditioned(cells, r, rules, i);
        sums[block] = sum;
    }

    private static void AimBlock(Index1D block, int size, WaterRules<T> rules, T keep, ArrayView<WaterCell<T>> cells, ArrayView<T> r, ArrayView<T> d)
    {
        var end = IntrinsicMath.Min((block + 1) * size, cells.IntLength);
        for (var i = block * size; i < end; i++)
            d[i] = Preconditioned(cells, r, rules, i) + (keep == T.Zero ? T.Zero : d[i] * keep);
    }

    private static void CorrectBlock(Index1D block, int size, WaterRules<T> rules, T dt, ArrayView<WaterCell<T>> cells, ArrayView<T> p, ArrayView<Vec3<T>> velocity, ArrayView<Vec3<T>> faces, ArrayView<WaterState<T>> to)
    {
        var end = IntrinsicMath.Min((block + 1) * size, cells.IntLength);
        for (var i = block * size; i < end; i++)
            CorrectKernel(i, rules, dt, cells, p, velocity, faces, to);
    }

    /// <summary>圧力の差で、面と格子の速度を直す。格子の速度は、両側の面が受けた変化の平均だけ変える。</summary>
    private static void CorrectKernel(int i, WaterRules<T> rules, T dt, ArrayView<WaterCell<T>> cells, ArrayView<T> p, ArrayView<Vec3<T>> velocity, ArrayView<Vec3<T>> faces, ArrayView<WaterState<T>> to)
    {
        int x = i % rules.X, y = i / rules.X % rules.Y, z = i / (rules.X * rules.Y);
        var (f, v) = (faces[i], velocity[i] + rules.Acceleration * dt);
        var wet = IsWet(cells[i]);
        for (var axis = 0; axis < 3; axis++)
        {
            if (rules.IsFlat(axis))
                continue;
            var fall = Component(rules.Acceleration, axis) * dt;
            var (sum, count) = (T.Zero, 0);
            for (var side = 0; side < 2; side++)
            {
                var at = Neighbor(rules, x, y, z, axis, side * 2 - 1);
                if (at < 0)
                {
                    // 壁は、壁に向かう力を打ち消す。水が少ない格子では、壁から離れる力は打ち消さない。
                    if (!wet && fall * TReal.From(side * 2 - 1) <= T.Zero)
                        continue;
                    sum -= fall;
                    count++;
                    continue;
                }
                var other = IsWet(cells[at]);
                if (!wet && !other)
                    continue;
                var change = Grip(cells[i].Mass, cells[at].Mass) * ((wet ? p[i] : T.Zero) - (other ? p[at] : T.Zero)) * TReal.From(side * 2 - 1);
                if (side == 0)
                    f += Unit(axis) * change;
                sum += change;
                count++;
            }
            if (count > 0)
                v += Unit(axis) * (sum / TReal.From(count));
            // 壁に向かって進む水は、壁で止まる。
            var along = Component(v, axis);
            if (!wet && (along < T.Zero && Neighbor(rules, x, y, z, axis, -1) < 0 || along > T.Zero && Neighbor(rules, x, y, z, axis, 1) < 0))
                v += Unit(axis) * -along;
        }
        faces[i] = f;
        to[i] = new() { Mass = cells[i].Mass, Momentum = v * cells[i].Mass };
    }

    private static void FastestBlock(Index1D block, int size, WaterRules<T> rules, ArrayView<Vec3<T>> faces, ArrayView<T> most)
    {
        var (max, end) = (T.Zero, IntrinsicMath.Min((block + 1) * size, faces.IntLength));
        for (var i = block * size; i < end; i++)
            max = T.Max(max, T.Max(T.Abs(faces[i].X), T.Max(T.Abs(faces[i].Y), T.Abs(faces[i].Z))));
        most[block] = max;
    }

    // ---- 格子 ----

    private static T Divergence(ArrayView<Vec3<T>> faces, WaterRules<T> rules, int x, int y, int z)
    {
        var sum = T.Zero;
        for (var axis = 0; axis < 3; axis++)
            sum += FaceSpeed(faces, rules, x, y, z, axis, 1) - FaceSpeed(faces, rules, x, y, z, axis, 0);
        return sum;
    }

    /// <summary>axis の方向に offset だけ離れた格子の、下側の面の速度。壁では 0。</summary>
    private static T FaceSpeed(ArrayView<Vec3<T>> faces, WaterRules<T> rules, int x, int y, int z, int axis, int offset)
    {
        var at = Neighbor(rules, x, y, z, axis, offset);
        return at < 0 ? T.Zero : Component(faces[at], axis);
    }

    /// <summary>axis の方向に offset だけ離れた格子の番号。壁の向こうは −1。</summary>
    private static int Neighbor(WaterRules<T> rules, int x, int y, int z, int axis, int offset)
    {
        int at = (axis == 0 ? x : axis == 1 ? y : z) + offset, size = rules.Size(axis);
        if (rules.Edge(axis) == FluidEdge.Periodic)
            at = (at + 2 * size) % size;
        if (at < 0 || at >= size)
            return -1;
        return axis == 0 ? rules.Index(at, y, z) : axis == 1 ? rules.Index(x, at, z) : rules.Index(x, y, at);
    }

    private static Vec3<T> Unit(int axis) => new(axis == 0 ? T.One : T.Zero, axis == 1 ? T.One : T.Zero, axis == 2 ? T.One : T.Zero);
    private static T Component(Vec3<T> v, int axis) => axis == 0 ? v.X : axis == 1 ? v.Y : v.Z;
}
