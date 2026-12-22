using System.Numerics;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>1つの格子の保存量。単位は ContinuumUnits を1とする。</summary>
public struct GprState<T> where T : unmanaged, INumber<T>
{
    public T Density;
    public Vec3<T> Momentum;
    public T Energy;
    /// <summary>変形していない状態への写像の勾配 A から単位行列を引いたもの。引いたまま持つと、小さな変形が FP32 の丸めで失われない。</summary>
    public Mat3<T> Distortion;

    public static GprState<T> operator +(GprState<T> a, GprState<T> b) => new()
    {
        Density = a.Density + b.Density, Momentum = a.Momentum + b.Momentum, Energy = a.Energy + b.Energy, Distortion = a.Distortion + b.Distortion,
    };

    public static GprState<T> operator *(GprState<T> a, T s) => new()
    {
        Density = a.Density * s, Momentum = a.Momentum * s, Energy = a.Energy * s, Distortion = a.Distortion * s,
    };
}

public struct GprMaterial<T> where T : unmanaged, INumber<T>
{
    /// <summary>変形していない時の密度、体積弾性率、横波の速さの2乗、縦波の速さ。</summary>
    public T Density, Bulk, ShearSpeed2, LongitudinalSpeed;
}

public struct GprGrid
{
    public int X, Y, Z;

    public readonly int Cells => X * Y * Z;
    public readonly int Index(int x, int y, int z) => (z * Y + y) * X + x;

    /// <summary>axis の方向に offset だけ離れた格子。端は反対側とつながる。</summary>
    public readonly int Neighbor(int x, int y, int z, int axis, int offset)
    {
        if (axis == 0) x = (x + offset + X) % X;
        else if (axis == 1) y = (y + offset + Y) % Y;
        else z = (z + offset + Z) % Z;
        return Index(x, y, z);
    }
}

/// <summary>
/// ニュートン極限の GPR 連続体。固体と流体を同じ方程式で表し、変形は A の時間発展から求める。
/// 空間2次精度の有限体積法と、2段のルンゲ・クッタ法で解く。
/// </summary>
/// <remarks>M1-T03 の時点では、周期的な領域を埋める1つの弾性体だけを扱う。真空と表面は T04、接触は T05 で加える。</remarks>
public sealed class GprSolver<T, TReal> : IContinuumSolver where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
{
    private readonly Accelerator accelerator;
    private readonly GprGrid grid;
    private readonly ContinuumUnits units;
    private readonly GprMaterial<T> material;
    private readonly T step;
    private readonly Action<Index1D, GprGrid, GprMaterial<T>, T, T, ArrayView<GprState<T>>, ArrayView<GprState<T>>, ArrayView<GprState<T>>> advance;
    private MemoryBuffer1D<GprState<T>, Stride1D.Dense> state;
    private MemoryBuffer1D<GprState<T>, Stride1D.Dense> next;
    private readonly MemoryBuffer1D<GprState<T>, Stride1D.Dense> stage;

    /// <param name="courant">最も速い弾性波が1ステップに進む距離。格子の幅を1とする。3方向の流束を同時に足すため、1/3 より小さくする。</param>
    public GprSolver(Accelerator accelerator, ContinuumGrid domain, IReadOnlyList<ContinuumBody> bodies, double courant = 0.25)
    {
        if (bodies.Count != 1 || domain.EdgeX != Edge.Periodic || domain.EdgeY != Edge.Periodic || domain.EdgeZ != Edge.Periodic)
            throw new NotSupportedException("周期的な領域を埋める1つの物体だけを扱える");
        this.accelerator = accelerator;
        grid = new() { X = domain.X, Y = domain.Y, Z = domain.Z };
        units = ContinuumUnits.For(domain, bodies);
        TimeStep = courant * units.Time;
        step = TReal.From(courant);
        var m = bodies[0].Material;
        material = new()
        {
            Density = TReal.From(m.Density / units.Density),
            Bulk = TReal.From((m.Lambda + m.Shear * 2 / 3) / units.Stress),
            ShearSpeed2 = TReal.From(m.ShearSpeed * m.ShearSpeed / (units.Speed * units.Speed)),
            LongitudinalSpeed = TReal.From(m.LongitudinalSpeed / units.Speed),
        };

        var initial = new GprState<T>[grid.Cells];
        for (var i = 0; i < initial.Length; i++)
        {
            var v = bodies[0].Velocity(Center(i)) * (1 / units.Speed);
            initial[i] = new()
            {
                Density = material.Density, Momentum = new Vec3<T>(TReal.From(v.X), TReal.From(v.Y), TReal.From(v.Z)) * material.Density,
                Energy = TReal.From(Vector3D.Dot(v, v) / 2) * material.Density,
            };
        }
        state = accelerator.Allocate1D(initial);
        next = accelerator.Allocate1D<GprState<T>>(initial.Length);
        stage = accelerator.Allocate1D<GprState<T>>(initial.Length);
        advance = accelerator.LoadAutoGroupedStreamKernel<Index1D, GprGrid, GprMaterial<T>, T, T, ArrayView<GprState<T>>, ArrayView<GprState<T>>, ArrayView<GprState<T>>>(AdvanceKernel);
    }

    public double TimeStep { get; }
    public double Time => Steps * TimeStep;
    public long Steps { get; private set; }

    public void Step(int count = 1)
    {
        for (var i = 0; i < count; i++)
        {
            advance(grid.Cells, grid, material, step, T.Zero, state.View, state.View, stage.View);
            advance(grid.Cells, grid, material, step, TReal.From(0.5), stage.View, state.View, next.View);
            (state, next) = (next, state);
            Steps++;
        }
        accelerator.Synchronize();
    }

    public IEnumerable<MaterialSample> Samples() => state.GetAsArray1D().Select((q, i) => new MaterialSample(0,
        TReal.ToDouble(q.Density) * units.Mass, Center(i), ToVector(q.Momentum) * (units.Speed / TReal.ToDouble(q.Density))));

    public ConservedTotals[] Totals()
    {
        var total = new ConservedTotals();
        foreach (var (q, i) in state.GetAsArray1D().Select((q, i) => (q, i)))
        {
            var mass = TReal.ToDouble(q.Density) * units.Mass;
            var momentum = ToVector(q.Momentum) * (units.Mass * units.Speed);
            var kinetic = Vector3D.Dot(momentum, momentum) / (2 * mass);
            total += new ConservedTotals(mass, momentum, Vector3D.Cross(Center(i), momentum), kinetic, TReal.ToDouble(q.Energy) * units.Mass * units.Speed * units.Speed - kinetic);
        }
        return [total];
    }

    public void Dispose()
    {
        state.Dispose();
        next.Dispose();
        stage.Dispose();
    }

    private Vector3D Center(int i) => new Vector3D(i % grid.X + 0.5, i / grid.X % grid.Y + 0.5, i / (grid.X * grid.Y) + 0.5) * units.Length;
    private static Vector3D ToVector(Vec3<T> v) => new(TReal.ToDouble(v.X), TReal.ToDouble(v.Y), TReal.ToDouble(v.Z));

    /// <summary>result = keep · original + (1 − keep) · (current + dt · 変化率)。</summary>
    private static void AdvanceKernel(Index1D index, GprGrid grid, GprMaterial<T> material, T dt, T keep,
        ArrayView<GprState<T>> current, ArrayView<GprState<T>> original, ArrayView<GprState<T>> result)
    {
        int i = index, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        var center = current[i];
        var rate = new GprState<T>();
        for (var axis = 0; axis < 3; axis++)
        {
            var a = current[grid.Neighbor(x, y, z, axis, -2)];
            var b = current[grid.Neighbor(x, y, z, axis, -1)];
            var d = current[grid.Neighbor(x, y, z, axis, 1)];
            var e = current[grid.Neighbor(x, y, z, axis, 2)];
            var half = TReal.From(0.5);
            var slope = Slope(b, center, d);
            var (low, high) = (center + slope * -half, center + slope * half);
            var (below, above) = (b + Slope(a, b, center) * half, d + Slope(center, d, e) * -half);
            rate += Face(below, low, axis, material, true) + Face(high, above, axis, material, false);
            // 格子の中での A の変化。
            rate.Distortion += Transport(center, slope.Distortion, Velocity(high) - Velocity(low), axis) * -T.One;
        }
        result[index] = original[index] * keep + (center + rate * dt) * (T.One - keep);
    }

    private static Vec3<T> Velocity(GprState<T> q) => q.Momentum * (T.One / q.Density);
    private static T Component(Vec3<T> v, int axis) => axis == 0 ? v.X : axis == 1 ? v.Y : v.Z;

    /// <summary>面の両側の状態 l、r から、面の一方の格子が受け取る変化。</summary>
    /// <param name="upper">true なら面の上側（r の側）の格子。</param>
    private static GprState<T> Face(GprState<T> l, GprState<T> r, int axis, GprMaterial<T> material, bool upper)
    {
        var half = TReal.From(0.5);
        var (vl, vr) = (Velocity(l), Velocity(r));
        var speed = material.LongitudinalSpeed + T.Max(T.Abs(Component(vl, axis)), T.Abs(Component(vr, axis)));
        var jump = r + l * -T.One;
        // 保存量は両側で同じ流束をやり取りするので、合計が変わらない。
        var flux = (Flux(l, vl, axis, material) + Flux(r, vr, axis, material)) * half + jump * (-half * speed);
        var change = flux * (upper ? T.One : -T.One);
        // A の式は流束の形に書けないため、面での跳びを両側の格子に分ける。
        change.Distortion = Transport((l + r) * half, jump.Distortion, vr - vl, axis) * -half + jump.Distortion * (upper ? -half * speed : half * speed);
        return change;
    }

    /// <summary>A の変化のうち axis の方向の微分による分: v·∂A + (A ∂v) ⊗ e。</summary>
    private static Mat3<T> Transport(GprState<T> q, Mat3<T> distortion, Vec3<T> velocity, int axis)
    {
        var stretch = velocity + q.Distortion * velocity;
        var e = new Vec3<T>(axis == 0 ? T.One : T.Zero, axis == 1 ? T.One : T.Zero, axis == 2 ? T.One : T.Zero);
        return distortion * Component(Velocity(q), axis) + Mat3<T>.Outer(stretch, e);
    }

    private static GprState<T> Flux(GprState<T> q, Vec3<T> v, int axis, GprMaterial<T> material)
    {
        // G = AᵀA。G − I を直接求め、応力 −p I − ρ cs² G dev G を作る。
        var a = q.Distortion;
        var g = a + a.Transposed() + a.Transposed() * a;
        var deviator = g.PlusDiagonal(-g.Trace() / TReal.From(3));
        var shear = (deviator + g * deviator) * (-q.Density * material.ShearSpeed2);
        var stress = shear.PlusDiagonal(-material.Bulk * a.DeterminantMinusOne());
        // 応力は対称なので、axis の行と列は同じ。
        var traction = axis == 0 ? new Vec3<T>(stress.M00, stress.M10, stress.M20)
            : axis == 1 ? new Vec3<T>(stress.M01, stress.M11, stress.M21) : new Vec3<T>(stress.M02, stress.M12, stress.M22);
        var normal = Component(v, axis);
        return new() { Density = q.Density * normal, Momentum = q.Momentum * normal - traction, Energy = q.Energy * normal - Vec3<T>.Dot(traction, v) };
    }

    private static GprState<T> Slope(GprState<T> a, GprState<T> b, GprState<T> c)
    {
        var (l, r) = (b + a * -T.One, c + b * -T.One);
        return new()
        {
            Density = Limit(l.Density, r.Density), Momentum = Limit(l.Momentum, r.Momentum), Energy = Limit(l.Energy, r.Energy),
            Distortion = new()
            {
                M00 = Limit(l.Distortion.M00, r.Distortion.M00), M01 = Limit(l.Distortion.M01, r.Distortion.M01), M02 = Limit(l.Distortion.M02, r.Distortion.M02),
                M10 = Limit(l.Distortion.M10, r.Distortion.M10), M11 = Limit(l.Distortion.M11, r.Distortion.M11), M12 = Limit(l.Distortion.M12, r.Distortion.M12),
                M20 = Limit(l.Distortion.M20, r.Distortion.M20), M21 = Limit(l.Distortion.M21, r.Distortion.M21), M22 = Limit(l.Distortion.M22, r.Distortion.M22),
            },
        };
    }

    private static Vec3<T> Limit(Vec3<T> l, Vec3<T> r) => new(Limit(l.X, r.X), Limit(l.Y, r.Y), Limit(l.Z, r.Z));

    /// <summary>
    /// 両隣との差から決める傾き。差が大きく違う所（表面や衝撃波）では小さい方に寄せて振動を防ぎ、
    /// なめらかな所では平均になって2次精度を保つ。
    /// </summary>
    private static T Limit(T l, T r)
    {
        var smooth = TReal.From(1e-3);
        var (l2, r2) = (l * l, r * r);
        return ((r2 + smooth) * l + (l2 + smooth) * r) / (l2 + r2 + smooth + smooth);
    }
}
