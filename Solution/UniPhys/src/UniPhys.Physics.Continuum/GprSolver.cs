using System.Numerics;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>1つの物体が1つの格子に持つ量。単位は ContinuumUnits を1とし、格子の体積あたりで表す。</summary>
public struct GprState<T> where T : unmanaged, INumber<T>
{
    /// <summary>格子の中の物体の質量。物体が無ければ 0。</summary>
    public T Mass;
    public Vec3<T> Momentum;
    public T Energy;
    /// <summary>質量 ×（変形していない状態への写像の勾配 A − I）。引いたまま持つと、小さな変形が FP32 の丸めで失われない。</summary>
    public Mat3<T> Distortion;

    public static GprState<T> operator +(GprState<T> a, GprState<T> b) => new()
    {
        Mass = a.Mass + b.Mass, Momentum = a.Momentum + b.Momentum, Energy = a.Energy + b.Energy, Distortion = a.Distortion + b.Distortion,
    };

    public static GprState<T> operator *(GprState<T> a, T s) => new()
    {
        Mass = a.Mass * s, Momentum = a.Momentum * s, Energy = a.Energy * s, Distortion = a.Distortion * s,
    };
}

public struct GprMaterial<T> where T : unmanaged, INumber<T>
{
    /// <summary>変形していない時の密度、体積弾性率、横波の速さの2乗、縦波と横波の速さ。</summary>
    public T Density, Bulk, ShearSpeed2, LongitudinalSpeed, ShearSpeed;
}

public struct GprGrid
{
    public int X, Y, Z;
    public Edge EdgeX, EdgeY, EdgeZ;

    public readonly int Cells => X * Y * Z;
    public readonly bool IsMirrored(int axis, int at) => at < 0 && (axis == 0 ? EdgeX : axis == 1 ? EdgeY : EdgeZ) == Edge.Mirror;
    public readonly int Index(int x, int y, int z) => (z * Y + y) * X + x;
}

/// <summary>質量で割った量。Mass が 0 なら、その格子に物体は無い。</summary>
public struct GprCell<T> where T : unmanaged, INumber<T>
{
    public T Mass, Energy;
    /// <summary>格子の体積のうち物体が占める割合。質量と変形から決まる。</summary>
    public T Fill;
    /// <summary>表面の外向きの法線。成分の絶対値の和を1とする。表面でない格子では 0。</summary>
    public Vec3<T> Facing;
    /// <summary>格子の中の表面の位置。Facing の各軸を正に折り返した座標で、Facing·x ≤ Cut の側に物体がある。</summary>
    public T Cut;
    /// <summary>力を伝える割合。Fill から、このステップで流れ出る分を除いた値。空になりかけた格子に大きな力がかかるのを防ぐ。</summary>
    public T Grip;
    /// <summary>ステップの始めの質量と、その時に物体が占めた割合。表面を通る質量は、ステップの始めの形から1ステップ分をまとめて求める。</summary>
    public T StartMass, StartFill;
    public Vec3<T> Velocity;
    public Mat3<T> Distortion;
}

/// <summary>面で他の物体から受ける、面に垂直な力。Lower は面の下側の格子、Upper は上側の格子が受ける分。</summary>
internal struct Contact<T> where T : unmanaged, INumber<T>
{
    public T Lower, Upper;

    public static Contact<T> operator +(Contact<T> a, Contact<T> b) => new() { Lower = a.Lower + b.Lower, Upper = a.Upper + b.Upper };
}

/// <summary>
/// ニュートン極限の GPR 連続体。固体と流体を同じ方程式で表し、変形は A の時間発展から求める。
/// 空間2次精度の有限体積法と、2段のルンゲ・クッタ法で解く。
/// </summary>
/// <remarks>
/// 真空は質量 0 の格子とする。格子を占める割合は「質量 ÷（変形していない密度 × det A）」で決まるため、割合だけの方程式は要らない。
/// 場は物体ごとに持ち、触れて押し合う面だけで力をやり取りする。摩擦は扱わない。
/// </remarks>
public sealed class GprSolver<T, TReal> : IContinuumSolver where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
{
    private readonly Accelerator accelerator;
    private readonly GprGrid grid;
    private readonly ContinuumUnits units;
    private readonly int bodyCount;
    private readonly T step;
    private readonly MemoryBuffer1D<GprMaterial<T>, Stride1D.Dense> materials;
    private readonly MemoryBuffer1D<GprState<T>, Stride1D.Dense> stage;
    private readonly MemoryBuffer1D<GprCell<T>, Stride1D.Dense> cells;
    private readonly Action<Index1D, GprGrid, ArrayView<GprMaterial<T>>, ArrayView<GprState<T>>, ArrayView<GprCell<T>>> divide, refresh;
    private readonly Action<Index1D, GprGrid, T, ArrayView<GprCell<T>>> orient;
    private readonly Action<Index1D, GprGrid, int, T, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>, ArrayView<GprState<T>>, ArrayView<GprState<T>>> advance;
    private MemoryBuffer1D<GprState<T>, Stride1D.Dense> state;
    private MemoryBuffer1D<GprState<T>, Stride1D.Dense> next;

    /// <param name="courant">最も速い弾性波が1ステップに進む距離。格子の幅を1とする。3方向の流束を同時に足すため、1/3 より小さくする。</param>
    public GprSolver(Accelerator accelerator, ContinuumGrid domain, IReadOnlyList<ContinuumBody> bodies, double courant = 0.25)
    {
        this.accelerator = accelerator;
        grid = new() { X = domain.X, Y = domain.Y, Z = domain.Z, EdgeX = domain.EdgeX, EdgeY = domain.EdgeY, EdgeZ = domain.EdgeZ };
        units = ContinuumUnits.For(domain, bodies);
        bodyCount = bodies.Count;
        TimeStep = courant * units.Time;
        step = TReal.From(courant);
        materials = accelerator.Allocate1D(bodies.Select(b => new GprMaterial<T>
        {
            Density = TReal.From(b.Material.Density / units.Density),
            Bulk = TReal.From((b.Material.Lambda + b.Material.Shear * 2 / 3) / units.Stress),
            ShearSpeed2 = TReal.From(Math.Pow(b.Material.ShearSpeed / units.Speed, 2)),
            LongitudinalSpeed = TReal.From(b.Material.LongitudinalSpeed / units.Speed),
            ShearSpeed = TReal.From(b.Material.ShearSpeed / units.Speed),
        }).ToArray());

        var initial = new GprState<T>[grid.Cells * bodyCount];
        for (var b = 0; b < bodyCount; b++)
        for (var i = 0; i < grid.Cells; i++)
        {
            var corner = new Vector3D(i % grid.X, i / grid.X % grid.Y, i / (grid.X * grid.Y));
            var (center, fill) = bodies[b].Share(corner * units.Length, units.Length);
            if (fill == 0)
                continue;
            var mass = fill * bodies[b].Material.Density / units.Density;
            var v = bodies[b].Velocity(center) * (1 / units.Speed);
            initial[b * grid.Cells + i] = new()
            {
                Mass = TReal.From(mass), Momentum = new(TReal.From(v.X * mass), TReal.From(v.Y * mass), TReal.From(v.Z * mass)),
                Energy = TReal.From(Vector3D.Dot(v, v) / 2 * mass),
            };
        }
        state = accelerator.Allocate1D(initial);
        next = accelerator.Allocate1D<GprState<T>>(initial.Length);
        stage = accelerator.Allocate1D<GprState<T>>(initial.Length);
        cells = accelerator.Allocate1D<GprCell<T>>(initial.Length);
        divide = accelerator.LoadAutoGroupedStreamKernel<Index1D, GprGrid, ArrayView<GprMaterial<T>>, ArrayView<GprState<T>>, ArrayView<GprCell<T>>>(DivideKernel);
        refresh = accelerator.LoadAutoGroupedStreamKernel<Index1D, GprGrid, ArrayView<GprMaterial<T>>, ArrayView<GprState<T>>, ArrayView<GprCell<T>>>(RefreshKernel);
        orient = accelerator.LoadAutoGroupedStreamKernel<Index1D, GprGrid, T, ArrayView<GprCell<T>>>(OrientKernel);
        advance = accelerator.LoadAutoGroupedStreamKernel<Index1D, GprGrid, int, T, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>, ArrayView<GprState<T>>, ArrayView<GprState<T>>>(AdvanceKernel);
    }

    public double TimeStep { get; }
    public double Time => Steps * TimeStep;
    public long Steps { get; private set; }

    public void Step(int count = 1)
    {
        for (var i = 0; i < count; i++)
        {
            // 中点法。半ステップ先の速度と変形を求め、それを使って1ステップ進める。
            var length = (int)state.Length;
            divide(length, grid, materials.View, state.View, cells.View);
            orient(length, grid, step, cells.View);
            advance(length, grid, bodyCount, step * TReal.From(0.5), materials.View, cells.View, state.View, stage.View);
            refresh(length, grid, materials.View, stage.View, cells.View);
            advance(length, grid, bodyCount, step, materials.View, cells.View, state.View, next.View);
            (state, next) = (next, state);
            Steps++;
        }
        accelerator.Synchronize();
    }

    public IEnumerable<MaterialSample> Samples()
    {
        var values = state.GetAsArray1D();
        var density = materials.GetAsArray1D().Select(m => TReal.ToDouble(m.Density)).ToArray();
        for (var i = 0; i < values.Length; i++)
            if (values[i].Mass > T.Zero)
                yield return new(i / grid.Cells, TReal.ToDouble(values[i].Mass) * units.Mass,
                    TReal.ToDouble(values[i].Mass) / (density[i / grid.Cells] * (1 + TReal.ToDouble((values[i].Distortion * (T.One / values[i].Mass)).DeterminantMinusOne()))) * Math.Pow(units.Length, 3),
                    Center(i % grid.Cells), ToVector(values[i].Momentum) * (units.Speed / TReal.ToDouble(values[i].Mass)));
    }

    public ConservedTotals[] Totals()
    {
        var result = new ConservedTotals[bodyCount];
        var values = state.GetAsArray1D();
        for (var i = 0; i < values.Length; i++)
        {
            var mass = TReal.ToDouble(values[i].Mass) * units.Mass;
            if (mass <= 0)
                continue;
            var momentum = ToVector(values[i].Momentum) * (units.Mass * units.Speed);
            var kinetic = Vector3D.Dot(momentum, momentum) / (2 * mass);
            result[i / grid.Cells] += new ConservedTotals(mass, momentum, Vector3D.Cross(Center(i % grid.Cells), momentum), kinetic,
                TReal.ToDouble(values[i].Energy) * units.Mass * units.Speed * units.Speed - kinetic);
        }
        return result;
    }

    public void Dispose()
    {
        materials.Dispose();
        state.Dispose();
        next.Dispose();
        stage.Dispose();
        cells.Dispose();
    }

    private Vector3D Center(int i) => new Vector3D(i % grid.X + 0.5, i / grid.X % grid.Y + 0.5, i / (grid.X * grid.Y) + 0.5) * units.Length;
    private static Vector3D ToVector(Vec3<T> v) => new(TReal.ToDouble(v.X), TReal.ToDouble(v.Y), TReal.ToDouble(v.Z));

    private static void DivideKernel(Index1D index, GprGrid grid, ArrayView<GprMaterial<T>> materials, ArrayView<GprState<T>> states, ArrayView<GprCell<T>> cells)
    {
        var c = Divide(states[index], materials[index / grid.Cells]);
        (c.StartMass, c.StartFill) = (c.Mass, c.Fill);
        cells[index] = c;
    }

    private static GprCell<T> Divide(GprState<T> q, GprMaterial<T> material)
    {
        if (q.Mass <= T.Zero)
            return new();
        var inverse = T.One / q.Mass;
        var c = new GprCell<T> { Mass = q.Mass, Energy = q.Energy * inverse, Velocity = q.Momentum * inverse, Distortion = q.Distortion * inverse };
        c.Fill = T.Min(T.One, c.Mass / (material.Density * (T.One + c.Distortion.DeterminantMinusOne())));
        c.Grip = c.Fill;
        return c;
    }

    /// <summary>半ステップ先の値に置き換える。表面の向きと位置は、ステップの始めの値を残す。</summary>
    private static void RefreshKernel(Index1D index, GprGrid grid, ArrayView<GprMaterial<T>> materials, ArrayView<GprState<T>> states, ArrayView<GprCell<T>> cells)
    {
        var start = cells[index];
        var c = Divide(states[index], materials[index / grid.Cells]);
        // 途中で空になった格子は、ステップの始めの値のまま使う。
        if (c.Mass == T.Zero)
            c = start;
        else if (start.Mass > T.Zero)
            (c.Facing, c.Cut, c.Grip) = (start.Facing, start.Cut, start.Grip);
        (c.StartMass, c.StartFill) = (start.Mass, start.Fill);
        cells[index] = c;
    }

    /// <summary>
    /// 表面の格子で、表面を平面とみなして向きと位置を求める（PLIC）。Facing と Cut だけを書くので、隣の格子の計算とは干渉しない。
    /// </summary>
    private static void OrientKernel(Index1D index, GprGrid grid, T dt, ArrayView<GprCell<T>> all)
    {
        int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        var fill = all[index].Fill;
        if (fill == T.Zero || fill >= T.One)
            return;
        // 周りの27格子が占める割合の勾配から向きを求める（Youngs の方法）。
        var cells = all.SubView(body * grid.Cells, grid.Cells);
        var n = new Vec3<T>();
        for (var dz = -1; dz <= 1; dz++)
        for (var dy = -1; dy <= 1; dy++)
        for (var dx = -1; dx <= 1; dx++)
        {
            int ix = Wrap(x + dx, grid.X, grid.EdgeX), iy = Wrap(y + dy, grid.Y, grid.EdgeY), iz = Wrap(z + dz, grid.Z, grid.EdgeZ);
            if (ix < 0 || iy < 0 || iz < 0)
                continue;
            var weight = cells[grid.Index(ix, iy, iz)].Fill * TReal.From((dx == 0 ? 2 : 1) * (dy == 0 ? 2 : 1) * (dz == 0 ? 2 : 1) / 32.0);
            n += new Vec3<T>(TReal.From(-dx), TReal.From(-dy), TReal.From(-dz)) * weight;
        }
        var size = T.Abs(n.X) + T.Abs(n.Y) + T.Abs(n.Z);
        // 内部のわずかなむらを表面とみなさない。
        if (size < TReal.From(1e-2))
            return;
        n *= T.One / size;
        all[index].Facing = n;
        all[index].Cut = Plane.Cut<T, TReal>(T.Abs(n.X), T.Abs(n.Y), T.Abs(n.Z), fill);
        var c = all[index];
        var leaving = T.Zero;
        for (var axis = 0; axis < 3; axis++)
            leaving += Passing(c, axis, Component(c.Velocity, axis) > T.Zero, dt) * T.Abs(Component(c.Velocity, axis)) * dt;
        all[index].Grip = fill * T.Max(T.Zero, T.One - leaving);
    }

    /// <summary>axis に垂直な面のうち upper の側を、1ステップで通り抜ける厚さの中の質量の密度。格子の平均の密度を1とする。</summary>
    private static T Passing(GprCell<T> c, int axis, bool upper, T dt)
    {
        var n = Component(c.Facing, axis);
        var part = Plane.Slab<T, TReal>(T.Abs(n), T.Abs(Component(c.Facing, (axis + 1) % 3)), T.Abs(Component(c.Facing, (axis + 2) % 3)),
            c.Cut, T.Abs(Component(c.Velocity, axis)) * dt, n > T.Zero == upper);
        // 3方向から同時に流れ出ても、1ステップで流れ出る質量が格子の質量を超えないようにする。
        var total = (T.Abs(c.Velocity.X) + T.Abs(c.Velocity.Y) + T.Abs(c.Velocity.Z)) * dt;
        return T.Min(part / c.StartFill, TReal.From(0.9) / T.Max(total, TReal.From(1e-6)));
    }

    /// <summary>端の扱いに従って移した位置。領域の外で物体が無ければ −1。</summary>
    private static int Wrap(int at, int size, Edge edge)
    {
        if (edge == Edge.Mirror && at < 0) at = -1 - at;
        else if (edge == Edge.Periodic) at = (at + size) % size;
        return at < 0 || at >= size ? -1 : at;
    }

    /// <summary>axis の方向に offset だけ離れた格子の番号。端の扱いに従い、領域の外で物体が無ければ −1。</summary>
    private static int Neighbor(GprGrid grid, int x, int y, int z, int axis, int offset)
    {
        int at = (axis == 0 ? x : axis == 1 ? y : z) + offset, size = axis == 0 ? grid.X : axis == 1 ? grid.Y : grid.Z;
        var edge = axis == 0 ? grid.EdgeX : axis == 1 ? grid.EdgeY : grid.EdgeZ;
        at = Wrap(at, size, edge);
        if (at < 0)
            return -1;
        return axis == 0 ? grid.Index(at, y, z) : axis == 1 ? grid.Index(x, at, z) : grid.Index(x, y, at);
    }

    /// <summary>result = original + dt · 変化率。変化率は cells から求める。</summary>
    private static void AdvanceKernel(Index1D index, GprGrid grid, int bodyCount, T dt, ArrayView<GprMaterial<T>> materials,
        ArrayView<GprCell<T>> all, ArrayView<GprState<T>> original, ArrayView<GprState<T>> result)
    {
        int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        var material = materials[body];
        var cells = all.SubView(body * grid.Cells, grid.Cells);
        var center = Read(cells, grid, x, y, z, 0, 0);
        var half = TReal.From(0.5);
        var rate = new GprState<T>();
        var deform = new Mat3<T>();
        for (var axis = 0; axis < 3; axis++)
        {
            var b = Read(cells, grid, x, y, z, axis, -1);
            var d = Read(cells, grid, x, y, z, axis, 1);
            if (center.Mass == T.Zero && b.Mass == T.Zero && d.Mass == T.Zero)
                continue;
            var a = Read(cells, grid, x, y, z, axis, -2);
            var e = Read(cells, grid, x, y, z, axis, 2);
            var (contactBelow, contactAbove) = (new Contact<T>(), new Contact<T>());
            for (var other = 0; other < bodyCount; other++)
            {
                if (other == body)
                    continue;
                contactBelow += Touch(all, grid, materials, body, other, x, y, z, axis, -1, b, center);
                contactAbove += Touch(all, grid, materials, body, other, x, y, z, axis, 0, center, d);
            }
            var (below, vBelow) = Face(Extrapolate(a, b, center, half, axis, dt), Extrapolate(b, center, d, -half, axis, dt), axis, material, contactBelow, true);
            var (above, vAbove) = Face(Extrapolate(b, center, d, half, axis, dt), Extrapolate(center, d, e, -half, axis, dt), axis, material, contactAbove, false);
            rate += below + above * -T.One;
            // DA/Dt = −A ∇v。面の速度の差から求めるので、質量の移動と食い違わない。
            var stretch = vAbove - vBelow;
            deform += Mat3<T>.Outer(stretch + center.Distortion * stretch, Unit(axis));
        }
        // 質量の出入りの後に残る分だけが変形する。出ていく前の質量を使うと、空になりかけた格子の変形が大きくなりすぎる。
        rate.Distortion += deform * -T.Max(T.Zero, T.Min(center.Mass, center.Mass + rate.Mass * dt));
        var q = original[index] + rate * dt;
        // 物体が抜けた後に残る、丸め程度の質量は捨てる。
        result[index] = q.Mass > TReal.From(1e-6) ? q : new GprState<T>();
    }

    private static Vec3<T> Unit(int axis) => new(axis == 0 ? T.One : T.Zero, axis == 1 ? T.One : T.Zero, axis == 2 ? T.One : T.Zero);
    private static T Component(Vec3<T> v, int axis) => axis == 0 ? v.X : axis == 1 ? v.Y : v.Z;

    /// <summary>axis の方向に offset だけ離れた格子。領域の外は、端の扱いに従って内側の格子から作る。</summary>
    private static GprCell<T> Read(ArrayView<GprCell<T>> cells, GprGrid grid, int x, int y, int z, int axis, int offset)
    {
        var at = Neighbor(grid, x, y, z, axis, offset);
        if (at < 0)
            return new();
        var c = cells[at];
        if (grid.IsMirrored(axis, (axis == 0 ? x : axis == 1 ? y : z) + offset))
        {
            // 面に垂直な速度と、A の「垂直と平行が1つずつ」の成分は、鏡に映すと符号が変わる。
            var n = Unit(axis);
            var s = new Vec3<T>(T.One - n.X - n.X, T.One - n.Y - n.Y, T.One - n.Z - n.Z);
            c.Velocity = new(c.Velocity.X * s.X, c.Velocity.Y * s.Y, c.Velocity.Z * s.Z);
            c.Facing = new(c.Facing.X * s.X, c.Facing.Y * s.Y, c.Facing.Z * s.Z);
            var m = Mat3<T>.Outer(s, s);
            var a = c.Distortion;
            c.Distortion = new()
            {
                M00 = a.M00, M01 = a.M01 * m.M01, M02 = a.M02 * m.M02,
                M10 = a.M10 * m.M10, M11 = a.M11, M12 = a.M12 * m.M12,
                M20 = a.M20 * m.M20, M21 = a.M21 * m.M21, M22 = a.M22,
            };
        }
        return c;
    }

    /// <summary>格子 c の中の分布を隣の a、b から決め、中心から shift だけ離れた面での値を求める。</summary>
    private static GprCell<T> Extrapolate(GprCell<T> a, GprCell<T> c, GprCell<T> b, T shift, int axis, T dt)
    {
        if (c.Mass == T.Zero)
            return c;
        var full = TReal.From(0.99);
        var surface = a.Fill < full || b.Fill < full || c.Fill < full;
        if (surface)
        {
            // 表面では、質量の分布が広がらないよう、1ステップで面を通り抜ける厚さの中に物体が占める割合だけを流す。
            c.Mass = c.StartMass;
            if (Vec3<T>.Dot(c.Facing, c.Facing) > T.Zero)
                c.Mass *= Passing(c, axis, shift > T.Zero, dt);
        }
        else
            c.Mass += Smooth(c.Mass - a.Mass, b.Mass - c.Mass) * shift;
        // 物体の無い側には速度も変形も無いので、傾きは物体のある側だけから決める。
        if (a.Mass == T.Zero || b.Mass == T.Zero)
            return c;
        c.Energy += Smooth(c.Energy - a.Energy, b.Energy - c.Energy) * shift;
        c.Velocity += Smooth(c.Velocity - a.Velocity, b.Velocity - c.Velocity) * shift;
        var (l, r) = (c.Distortion + a.Distortion * -T.One, b.Distortion + c.Distortion * -T.One);
        c.Distortion += new Mat3<T>
        {
            M00 = Smooth(l.M00, r.M00), M01 = Smooth(l.M01, r.M01), M02 = Smooth(l.M02, r.M02),
            M10 = Smooth(l.M10, r.M10), M11 = Smooth(l.M11, r.M11), M12 = Smooth(l.M12, r.M12),
            M20 = Smooth(l.M20, r.M20), M21 = Smooth(l.M21, r.M21), M22 = Smooth(l.M22, r.M22),
        } * shift;
        return c;
    }

    private static Vec3<T> Smooth(Vec3<T> l, Vec3<T> r) => new(Smooth(l.X, r.X), Smooth(l.Y, r.Y), Smooth(l.Z, r.Z));

    /// <summary>
    /// 両隣との差から決める傾き。差が大きく違う所（衝撃波）では小さい方に寄せて振動を防ぎ、
    /// なめらかな所では平均になって2次精度を保つ。
    /// </summary>
    private static T Smooth(T l, T r)
    {
        var small = TReal.From(1e-3);
        var (l2, r2) = (l * l, r * r);
        return ((r2 + small) * l + (l2 + small) * r) / (l2 + r2 + small + small);
    }

    /// <summary>
    /// 格子の下側の面（at = −1）か上側の面（at = 0）で、別の物体と触れて受ける力。l、r は面の両側にある自分の格子。
    /// </summary>
    /// <remarks>
    /// 面の片側に自分、反対側に相手が露出している面積だけが触れる。力は2つの物体のリーマン問題から求め、押し合う時だけ働かせる。
    /// 2つの物体が同じ式で同じ値を求めるので、作用と反作用は等しい。
    /// </remarks>
    private static Contact<T> Touch(ArrayView<GprCell<T>> all, GprGrid grid, ArrayView<GprMaterial<T>> materials, int body, int other,
        int x, int y, int z, int axis, int at, GprCell<T> l, GprCell<T> r)
    {
        var others = all.SubView(other * grid.Cells, grid.Cells);
        var (ol, or) = (Read(others, grid, x, y, z, axis, at), Read(others, grid, x, y, z, axis, at + 1));
        var lower = T.Min(l.Fill - r.Fill, or.Fill - ol.Fill);
        var upper = T.Min(r.Fill - l.Fill, ol.Fill - or.Fill);
        if (lower <= T.Zero && upper <= T.Zero)
            return new();
        // 間にすき間がある間は触れていない。
        var (sumL, sumR) = (l.Fill + ol.Fill, r.Fill + or.Fill);
        var gap = T.Max(T.Zero, T.One - sumL) + T.Max(T.Zero, T.One - sumR);
        if (gap > TReal.From(1e-3))
            return new();

        // 自分から相手へ向かう向き。占める割合の差の勾配から求める。
        var own = all.SubView(body * grid.Cells, grid.Cells);
        var quarter = TReal.From(0.25);
        var n = Unit(axis) * (or.Fill - ol.Fill - r.Fill + l.Fill);
        for (var side = 1; side < 3; side++)
        {
            var across = (axis + side) % 3;
            var slope = T.Zero;
            for (var k = 0; k < 2; k++)
                slope += Exposure(own, others, grid, x, y, z, axis, at + k, across, 1) - Exposure(own, others, grid, x, y, z, axis, at + k, across, -1);
            n += Unit(across) * (slope * quarter);
        }
        n *= T.One / TReal.Sqrt(Vec3<T>.Dot(n, n));

        var (mine, theirs) = lower > T.Zero ? (l, or) : (r, ol);
        var (m1, m2) = (materials[body], materials[other]);
        var (z1, z2) = (m1.Density * m1.LongitudinalSpeed, m2.Density * m2.LongitudinalSpeed);
        var (s1, s2) = (Vec3<T>.Dot(n, Stress(mine, m1) * n), Vec3<T>.Dot(n, Stress(theirs, m2) * n));
        var stress = (z2 * s1 + z1 * s2 + z1 * z2 * Vec3<T>.Dot(theirs.Velocity - mine.Velocity, n)) / (z1 + z2);
        // 重なった分は、その厚さだけ縮んだ時の圧力で押し戻す。
        var overlap = T.Max(T.Zero, sumL - T.One) + T.Max(T.Zero, sumR - T.One);
        stress -= overlap * T.Min(z1 * m1.LongitudinalSpeed, z2 * m2.LongitudinalSpeed);
        if (stress >= T.Zero)
            return new();
        return lower > T.Zero ? new() { Lower = stress * lower } : new() { Upper = stress * upper };
    }

    /// <summary>面に沿った隣の格子での、相手と自分が占める割合の差。</summary>
    private static T Exposure(ArrayView<GprCell<T>> own, ArrayView<GprCell<T>> others, GprGrid grid, int x, int y, int z, int axis, int along, int across, int offset)
    {
        if (axis == 0) x += along;
        else if (axis == 1) y += along;
        else z += along;
        // 対称面や周期の外側でも正しく読めるよう、面の方向の位置を先に領域の中へ移す。
        int size = axis == 0 ? grid.X : axis == 1 ? grid.Y : grid.Z, at = axis == 0 ? x : axis == 1 ? y : z;
        var edge = axis == 0 ? grid.EdgeX : axis == 1 ? grid.EdgeY : grid.EdgeZ;
        if (at < 0) at = edge == Edge.Mirror ? -1 - at : at + size;
        else if (at >= size) at -= size;
        if (axis == 0) x = at;
        else if (axis == 1) y = at;
        else z = at;
        return Read(others, grid, x, y, z, across, offset).Fill - Read(own, grid, x, y, z, across, offset).Fill;
    }

    /// <summary>
    /// 面を通る流束と、面の速度。弾性波のリーマン問題を線形化して解く。片側が真空なら、面にかかる力が 0 の自由表面になる。
    /// </summary>
    private static (GprState<T> Flux, Vec3<T> Velocity) Face(GprCell<T> l, GprCell<T> r, int axis, GprMaterial<T> material, Contact<T> contact, bool upper)
    {
        // 面での質量は、物体のある格子でも 0 になることがあるため、割合で見分ける。
        if (l.Grip == T.Zero && r.Grip == T.Zero)
            return (new(), new());
        var (tl, tr) = (Traction(l, axis, material), Traction(r, axis, material));
        // 音響インピーダンス。物体が占める割合だけ力を伝える。
        var density = material.Density;
        T fl = l.Grip * density, fr = r.Grip * density;
        var normal = Unit(axis);
        var total = T.One / (fl + fr);
        var pull = tr - tl;
        Vec3<T> speeds = new Vec3<T>(material.ShearSpeed, material.ShearSpeed, material.ShearSpeed) + normal * (material.LongitudinalSpeed - material.ShearSpeed);
        // 他の物体から受ける力は面に垂直で、その分だけ面の両側の力が食い違う。
        var push = normal * ((contact.Lower - contact.Upper) / material.LongitudinalSpeed);
        var velocity = (l.Velocity * fl + r.Velocity * fr + push + new Vec3<T>(pull.X / speeds.X, pull.Y / speeds.Y, pull.Z / speeds.Z)) * total;
        var relative = upper ? r.Velocity - velocity : velocity - l.Velocity;
        var traction = (upper ? tr : tl) + new Vec3<T>(relative.X * speeds.X, relative.Y * speeds.Y, relative.Z * speeds.Z) * (upper ? fr : fl);

        var through = Component(velocity, axis);
        var up = through >= T.Zero ? l : r;
        var mass = up.Mass * through;
        return (new()
        {
            Mass = mass, Momentum = up.Velocity * mass - traction, Energy = up.Energy * mass - Vec3<T>.Dot(traction, velocity), Distortion = up.Distortion * mass,
        }, velocity);
    }

    /// <summary>axis に垂直な面にかかる力。応力に、力を伝える割合を掛ける。</summary>
    private static Vec3<T> Traction(GprCell<T> q, int axis, GprMaterial<T> material) =>
        q.Fill == T.Zero ? new() : Stress(q, material) * Unit(axis) * q.Grip;

    /// <summary>応力 −p I − ρ cs² G dev G。G = AᵀA で、G − I を直接求める。</summary>
    private static Mat3<T> Stress(GprCell<T> q, GprMaterial<T> material)
    {
        var a = q.Distortion;
        var g = a + a.Transposed() + a.Transposed() * a;
        var deviator = g.PlusDiagonal(-g.Trace() / TReal.From(3));
        var volume = a.DeterminantMinusOne();
        var shear = (deviator + g * deviator) * (-material.Density * (T.One + volume) * material.ShearSpeed2);
        return shear.PlusDiagonal(-material.Bulk * volume);
    }
}
