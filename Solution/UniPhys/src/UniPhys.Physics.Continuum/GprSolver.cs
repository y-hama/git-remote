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
    public readonly int Index(int x, int y, int z) => (z * Y + y) * X + x;
}

/// <summary>質量で割った量。Mass が 0 なら、その格子に物体は無い。</summary>
public struct GprCell<T> where T : unmanaged, INumber<T>
{
    public T Mass, Energy;
    /// <summary>格子の体積のうち物体が占める割合。質量と変形から決まる。</summary>
    public T Fill;
    public Vec3<T> Velocity;
    public Mat3<T> Distortion;
}

/// <summary>
/// ニュートン極限の GPR 連続体。固体と流体を同じ方程式で表し、変形は A の時間発展から求める。
/// 空間2次精度の有限体積法と、2段のルンゲ・クッタ法で解く。
/// </summary>
/// <remarks>
/// 真空は質量 0 の格子とする。格子を占める割合は「質量 ÷（変形していない密度 × det A）」で決まるため、割合だけの方程式は要らない。
/// 物体どうしの接触は M1-T05 で加える。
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
    private readonly Action<Index1D, GprGrid, ArrayView<GprMaterial<T>>, ArrayView<GprState<T>>, ArrayView<GprCell<T>>> divide;
    private readonly Action<Index1D, GprGrid, T, T, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>, ArrayView<GprState<T>>, ArrayView<GprState<T>>, ArrayView<GprState<T>>> advance;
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
        advance = accelerator.LoadAutoGroupedStreamKernel<Index1D, GprGrid, T, T, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>, ArrayView<GprState<T>>, ArrayView<GprState<T>>, ArrayView<GprState<T>>>(AdvanceKernel);
    }

    public double TimeStep { get; }
    public double Time => Steps * TimeStep;
    public long Steps { get; private set; }

    public void Step(int count = 1)
    {
        for (var i = 0; i < count; i++)
        {
            Advance(T.Zero, state, stage);
            Advance(TReal.From(0.5), stage, next);
            (state, next) = (next, state);
            Steps++;
        }
        accelerator.Synchronize();
    }

    private void Advance(T keep, MemoryBuffer1D<GprState<T>, Stride1D.Dense> from, MemoryBuffer1D<GprState<T>, Stride1D.Dense> to)
    {
        divide((int)from.Length, grid, materials.View, from.View, cells.View);
        advance((int)from.Length, grid, step, keep, materials.View, cells.View, from.View, state.View, to.View);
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
        var q = states[index];
        var c = new GprCell<T>();
        if (q.Mass > T.Zero)
        {
            var inverse = T.One / q.Mass;
            c = new() { Mass = q.Mass, Energy = q.Energy * inverse, Velocity = q.Momentum * inverse, Distortion = q.Distortion * inverse };
            c.Fill = T.Min(T.One, c.Mass / (materials[index / grid.Cells].Density * (T.One + c.Distortion.DeterminantMinusOne())));
        }
        cells[index] = c;
    }

    /// <summary>result = keep · original + (1 − keep) · (current + dt · 変化率)。</summary>
    private static void AdvanceKernel(Index1D index, GprGrid grid, T dt, T keep, ArrayView<GprMaterial<T>> materials,
        ArrayView<GprCell<T>> all, ArrayView<GprState<T>> current, ArrayView<GprState<T>> original, ArrayView<GprState<T>> result)
    {
        int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        var material = materials[body];
        var cells = all.SubView(body * grid.Cells, grid.Cells);
        var center = Read(cells, grid, x, y, z, 0, 0);
        var half = TReal.From(0.5);
        var rate = new GprState<T>();
        for (var axis = 0; axis < 3; axis++)
        {
            var b = Read(cells, grid, x, y, z, axis, -1);
            var d = Read(cells, grid, x, y, z, axis, 1);
            if (center.Mass == T.Zero && b.Mass == T.Zero && d.Mass == T.Zero)
                continue;
            var a = Read(cells, grid, x, y, z, axis, -2);
            var e = Read(cells, grid, x, y, z, axis, 2);
            var (below, vBelow) = Face(Extrapolate(a, b, center, half), Extrapolate(b, center, d, -half), axis, material);
            var (above, vAbove) = Face(Extrapolate(b, center, d, half), Extrapolate(center, d, e, -half), axis, material);
            rate += below + above * -T.One;
            // DA/Dt = −A ∇v。面の速度の差から求めるので、質量の移動と食い違わない。
            var stretch = vAbove - vBelow;
            rate.Distortion += Mat3<T>.Outer(stretch + center.Distortion * stretch, Unit(axis)) * -center.Mass;
        }
        var q = original[index] * keep + (current[index] + rate * dt) * (T.One - keep);
        // 物体が抜けた後に残る、丸め程度の質量は捨てる。
        result[index] = q.Mass > TReal.From(1e-6) ? q : new GprState<T>();
    }

    private static Vec3<T> Unit(int axis) => new(axis == 0 ? T.One : T.Zero, axis == 1 ? T.One : T.Zero, axis == 2 ? T.One : T.Zero);
    private static T Component(Vec3<T> v, int axis) => axis == 0 ? v.X : axis == 1 ? v.Y : v.Z;

    /// <summary>axis の方向に offset だけ離れた格子。領域の外は、端の扱いに従って内側の格子から作る。</summary>
    private static GprCell<T> Read(ArrayView<GprCell<T>> cells, GprGrid grid, int x, int y, int z, int axis, int offset)
    {
        int at = axis == 0 ? x : axis == 1 ? y : z, size = axis == 0 ? grid.X : axis == 1 ? grid.Y : grid.Z;
        var edge = axis == 0 ? grid.EdgeX : axis == 1 ? grid.EdgeY : grid.EdgeZ;
        at += offset;
        var mirrored = edge == Edge.Mirror && at < 0;
        if (mirrored) at = -1 - at;
        else if (edge == Edge.Periodic) at = (at + size) % size;
        if (at < 0 || at >= size)
            return new();
        var c = cells[axis == 0 ? grid.Index(at, y, z) : axis == 1 ? grid.Index(x, at, z) : grid.Index(x, y, at)];
        if (mirrored)
        {
            // 面に垂直な速度と、A の「垂直と平行が1つずつ」の成分は、鏡に映すと符号が変わる。
            var n = Unit(axis);
            var s = new Vec3<T>(T.One - n.X - n.X, T.One - n.Y - n.Y, T.One - n.Z - n.Z);
            c.Velocity = new(c.Velocity.X * s.X, c.Velocity.Y * s.Y, c.Velocity.Z * s.Z);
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
    private static GprCell<T> Extrapolate(GprCell<T> a, GprCell<T> c, GprCell<T> b, T shift)
    {
        if (c.Mass == T.Zero)
            return c;
        var full = TReal.From(0.99);
        var surface = a.Fill < full || b.Fill < full || c.Fill < full;
        // 表面では、質量の分布が広がらないよう、許される範囲で最も急な傾きにする。
        c.Mass += (surface ? Steep(c.Mass - a.Mass, b.Mass - c.Mass) : Smooth(c.Mass - a.Mass, b.Mass - c.Mass)) * shift;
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

    /// <summary>superbee 制限関数。段差を2格子ほどの幅に保つ。</summary>
    private static T Steep(T l, T r)
    {
        if (l * r <= T.Zero)
            return T.Zero;
        var (p, q) = (T.Abs(l), T.Abs(r));
        var two = TReal.From(2);
        var s = T.Max(T.Min(two * p, q), T.Min(p, two * q));
        return l > T.Zero ? s : -s;
    }

    /// <summary>
    /// 面を通る流束と、面の速度。弾性波のリーマン問題を線形化して解く。片側が真空なら、面にかかる力が 0 の自由表面になる。
    /// </summary>
    private static (GprState<T> Flux, Vec3<T> Velocity) Face(GprCell<T> l, GprCell<T> r, int axis, GprMaterial<T> material)
    {
        // 面での質量は、物体のある格子でも 0 になることがあるため、割合で見分ける。
        if (l.Fill == T.Zero && r.Fill == T.Zero)
            return (new(), new());
        var (tl, tr) = (Traction(l, axis, material), Traction(r, axis, material));
        // 音響インピーダンス。物体が占める割合だけ力を伝える。
        var density = material.Density;
        T fl = l.Fill * density, fr = r.Fill * density;
        var normal = Unit(axis);
        var total = T.One / (fl + fr);
        var jump = r.Velocity - l.Velocity;
        var pull = tr - tl;
        Vec3<T> speeds = new Vec3<T>(material.ShearSpeed, material.ShearSpeed, material.ShearSpeed) + normal * (material.LongitudinalSpeed - material.ShearSpeed);
        var velocity = (l.Velocity * fl + r.Velocity * fr + new Vec3<T>(pull.X / speeds.X, pull.Y / speeds.Y, pull.Z / speeds.Z)) * total;
        var traction = (tl * fr + tr * fl + new Vec3<T>(jump.X * speeds.X, jump.Y * speeds.Y, jump.Z * speeds.Z) * (fl * fr)) * total;

        var through = Component(velocity, axis);
        var up = through >= T.Zero ? l : r;
        var mass = up.Mass * through;
        return (new()
        {
            Mass = mass, Momentum = up.Velocity * mass - traction, Energy = up.Energy * mass - Vec3<T>.Dot(traction, velocity), Distortion = up.Distortion * mass,
        }, velocity);
    }

    /// <summary>axis に垂直な面にかかる力。応力 −p I − ρ cs² G dev G に、物体が占める割合を掛ける。</summary>
    private static Vec3<T> Traction(GprCell<T> q, int axis, GprMaterial<T> material)
    {
        if (q.Fill == T.Zero)
            return new();
        // G = AᵀA。G − I を直接求める。
        var a = q.Distortion;
        var g = a + a.Transposed() + a.Transposed() * a;
        var deviator = g.PlusDiagonal(-g.Trace() / TReal.From(3));
        var volume = a.DeterminantMinusOne();
        var shear = (deviator + g * deviator) * (-material.Density * (T.One + volume) * material.ShearSpeed2);
        return shear.PlusDiagonal(-material.Bulk * volume) * Unit(axis) * q.Fill;
    }
}
