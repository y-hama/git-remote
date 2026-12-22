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
    /// <summary>格子の中の表面の面積 × 外向きの単位法線。格子の6面のうち物体が占める面積の差から決まる。</summary>
    public Vec3<T> Surface;
    /// <summary>向かい合う、他の物体の表面の面積。接触の力を分け合う重みに使う。</summary>
    public T Opposite;
    /// <summary>他の物体から受ける力と、その仕事率。</summary>
    public Vec3<T> Push;
    public T Power;
    /// <summary>ステップの始めの質量と、その時に物体が占めた割合。表面を通る質量は、ステップの始めの形から1ステップ分をまとめて求める。</summary>
    public T StartMass, StartFill;
    public Vec3<T> Velocity;
    public Mat3<T> Distortion;
}

/// <summary>1つの格子が、内部の応力と表面の力から受ける変化率。</summary>
public struct GprLoad<T> where T : unmanaged, INumber<T>
{
    public Vec3<T> Force;
    public T Power;
    /// <summary>速度の勾配 × 物体が占める割合。</summary>
    public Mat3<T> Gradient;
}

/// <summary>
/// ニュートン極限の GPR 連続体。固体と流体を同じ方程式で表し、変形は A の時間発展から求める。
/// 空間2次精度の有限体積法と、中点法で解く。
/// </summary>
/// <remarks>
/// 真空は質量 0 の格子とする。格子を占める割合は「質量 ÷（変形していない密度 × det A）」で決まるため、割合だけの方程式は要らない。
/// 表面は格子の中の平面で表し、面にかかる力は、物体がつながっている面積の分だけ伝える（埋め込み境界法）。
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
    private readonly Action<Index1D, GprGrid, ArrayView<GprCell<T>>> surface;
    private readonly Action<Index1D, GprGrid, int, ArrayView<GprCell<T>>> oppose;
    private readonly Action<Index1D, GprGrid, int, T, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>> touch;
    private readonly Action<Index1D, GprGrid, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>, ArrayView<GprState<T>>, ArrayView<GprState<T>>> merge;
    private readonly Action<Index1D, GprGrid, ArrayView<GprCell<T>>> orient;
    private readonly Action<Index1D, GprGrid, T, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>, ArrayView<GprState<T>>, ArrayView<GprState<T>>, ArrayView<GprLoad<T>>> advance;
    private readonly MemoryBuffer1D<GprLoad<T>, Stride1D.Dense> loads, shares;
    private readonly Action<Index1D, GprGrid, ArrayView<GprCell<T>>, ArrayView<GprLoad<T>>, ArrayView<GprLoad<T>>> share;
    private readonly Action<Index1D, GprGrid, T, ArrayView<GprCell<T>>, ArrayView<GprLoad<T>>, ArrayView<GprLoad<T>>, ArrayView<GprState<T>>> apply;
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
        orient = accelerator.LoadAutoGroupedStreamKernel<Index1D, GprGrid, ArrayView<GprCell<T>>>(OrientKernel);
        surface = accelerator.LoadAutoGroupedStreamKernel<Index1D, GprGrid, ArrayView<GprCell<T>>>(SurfaceKernel);
        oppose = accelerator.LoadAutoGroupedStreamKernel<Index1D, GprGrid, int, ArrayView<GprCell<T>>>(OpposeKernel);
        touch = accelerator.LoadAutoGroupedStreamKernel<Index1D, GprGrid, int, T, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>>(TouchKernel);
        merge = accelerator.LoadAutoGroupedStreamKernel<Index1D, GprGrid, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>, ArrayView<GprState<T>>, ArrayView<GprState<T>>>(MergeKernel);
        advance = accelerator.LoadAutoGroupedStreamKernel<Index1D, GprGrid, T, ArrayView<GprMaterial<T>>, ArrayView<GprCell<T>>, ArrayView<GprState<T>>, ArrayView<GprState<T>>, ArrayView<GprLoad<T>>>(AdvanceKernel);
        loads = accelerator.Allocate1D<GprLoad<T>>(initial.Length);
        shares = accelerator.Allocate1D<GprLoad<T>>(initial.Length);
        share = accelerator.LoadAutoGroupedStreamKernel<Index1D, GprGrid, ArrayView<GprCell<T>>, ArrayView<GprLoad<T>>, ArrayView<GprLoad<T>>>(ShareKernel);
        apply = accelerator.LoadAutoGroupedStreamKernel<Index1D, GprGrid, T, ArrayView<GprCell<T>>, ArrayView<GprLoad<T>>, ArrayView<GprLoad<T>>, ArrayView<GprState<T>>>(ApplyKernel);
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
            orient(length, grid, cells.View);
            surface(length, grid, cells.View);
            if (bodyCount > 1)
            {
                oppose(length, grid, bodyCount, cells.View);
                touch(length, grid, bodyCount, T.Zero, materials.View, cells.View);
            }
            advance(length, grid, step * TReal.From(0.5), materials.View, cells.View, state.View, next.View, loads.View);
            share(length, grid, cells.View, loads.View, shares.View);
            apply(length, grid, step * TReal.From(0.5), cells.View, loads.View, shares.View, next.View);
            merge(length, grid, materials.View, cells.View, next.View, stage.View);
            refresh(length, grid, materials.View, stage.View, cells.View);
            if (bodyCount > 1)
                touch(length, grid, bodyCount, step * TReal.From(0.5), materials.View, cells.View);
            advance(length, grid, step, materials.View, cells.View, state.View, stage.View, loads.View);
            share(length, grid, cells.View, loads.View, shares.View);
            apply(length, grid, step, cells.View, loads.View, shares.View, stage.View);
            merge(length, grid, materials.View, cells.View, stage.View, next.View);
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
        loads.Dispose();
        shares.Dispose();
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
        return c;
    }

    /// <summary>半ステップ先の値に置き換える。表面の向きと位置は、ステップの始めの値を残す。</summary>
    private static void RefreshKernel(Index1D index, GprGrid grid, ArrayView<GprMaterial<T>> materials, ArrayView<GprState<T>> states, ArrayView<GprCell<T>> cells)
    {
        var start = cells[index];
        var c = Divide(states[index], materials[index / grid.Cells]);
        // 途中で空になった格子は、ステップの始めの値のまま使う。
        if (c.Mass > T.Zero)
            (start.Mass, start.Energy, start.Velocity, start.Distortion) = (c.Mass, c.Energy, c.Velocity, c.Distortion);
        cells[index] = start;
    }

    /// <summary>
    /// 表面の格子で、表面を平面とみなして向きと位置を求める（PLIC）。Facing と Cut だけを書くので、隣の格子の計算とは干渉しない。
    /// </summary>
    private static void OrientKernel(Index1D index, GprGrid grid, ArrayView<GprCell<T>> all)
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
        // 内部のわずかなむらを表面とみなさない。わずかしか占めない格子は、周りも薄いことがあるため、必ず向きを求める。
        if (size < (fill > TReal.From(0.5) ? TReal.From(1e-2) : TReal.From(1e-20)))
            return;
        n *= T.One / size;
        all[index].Facing = n;
        all[index].Cut = Plane.Cut<T, TReal>(T.Abs(n.X), T.Abs(n.Y), T.Abs(n.Z), fill);
    }

    /// <summary>格子の中の表面の面積と向き。閉じた形なので、6面のうち物体が占める面積の差がそのまま表面になる。</summary>
    private static void SurfaceKernel(Index1D index, GprGrid grid, ArrayView<GprCell<T>> all)
    {
        int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        if (all[index].Fill == T.Zero)
            return;
        var cells = all.SubView(body * grid.Cells, grid.Cells);
        var c = Read(cells, grid, x, y, z, 0, 0);
        var s = new Vec3<T>();
        for (var axis = 0; axis < 3; axis++)
            s += Unit(axis) * (Aperture(Read(cells, grid, x, y, z, axis, -1), c, axis) - Aperture(c, Read(cells, grid, x, y, z, axis, 1), axis));
        all[index].Surface = s;
    }

    /// <summary>axis に垂直な面のうち、両側の格子の物体がつながっている面積。</summary>
    private static T Aperture(GprCell<T> l, GprCell<T> r, int axis) =>
        l.Fill == T.Zero || r.Fill == T.Zero ? T.Zero : T.Min(Wet(l, axis, true), Wet(r, axis, false));

    /// <summary>axis に垂直な面のうち upper の側で、物体が占める面積。</summary>
    private static T Wet(GprCell<T> c, int axis, bool upper)
    {
        if (Vec3<T>.Dot(c.Facing, c.Facing) == T.Zero)
            return T.One;
        var n = Component(c.Facing, axis);
        return Plane.Slab<T, TReal>(T.Abs(n), T.Abs(Component(c.Facing, (axis + 1) % 3)), T.Abs(Component(c.Facing, (axis + 2) % 3)), c.Cut, T.Zero, n > T.Zero == upper);
    }

    private static T Length(Vec3<T> v) => TReal.Sqrt(Vec3<T>.Dot(v, v));

    /// <summary>周りの27格子にある、他の物体の表面の面積のうち、自分と向かい合う分の和。</summary>
    private static void OpposeKernel(Index1D index, GprGrid grid, int bodyCount, ArrayView<GprCell<T>> all)
    {
        int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        var own = all[index].Surface;
        var size = Length(own);
        var sum = T.Zero;
        if (size > TReal.From(1e-4))
            for (var other = 0; other < bodyCount; other++)
                if (other != body)
                    for (var k = 0; k < 27; k++)
                    {
                        var c = Look(all.SubView(other * grid.Cells, grid.Cells), grid, x + k % 3 - 1, y + k / 3 % 3 - 1, z + k / 9 - 1);
                        sum += T.Max(T.Zero, -Vec3<T>.Dot(own, c.Surface));
                    }
        all[index].Opposite = sum / T.Max(size, TReal.From(1e-4));
    }

    /// <summary>
    /// 他の物体から受ける力。向かい合う表面の組ごとに、2つの物体のリーマン問題を解き、押し合う時だけ働かせる。
    /// </summary>
    /// <remarks>
    /// 組の力は2つの物体から見て同じ大きさで逆向きになるので、運動量と全エネルギーが保たれる。
    /// 表面の間のすき間は、格子の中の表面の位置から求める。すき間は、押し合う力を弱め、重なりは強める。
    /// </remarks>
    /// <param name="ahead">表面の位置を求めた時からの経過時間。</param>
    private static void TouchKernel(Index1D index, GprGrid grid, int bodyCount, T ahead, ArrayView<GprMaterial<T>> materials, ArrayView<GprCell<T>> all)
    {
        int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        var own = all[index];
        var (push, power) = (new Vec3<T>(), T.Zero);
        if (own.Opposite > TReal.From(1e-4))
        {
            var (normal1, level1) = Level(own);
            var m1 = materials[body];
            var stress1 = Stress(own, m1);
            var z1 = m1.Density * m1.LongitudinalSpeed;
            for (var other = 0; other < bodyCount; other++)
            {
                if (other == body)
                    continue;
                var m2 = materials[other];
                var z2 = m2.Density * m2.LongitudinalSpeed;
                for (var k = 0; k < 27; k++)
                {
                    int dx = k % 3 - 1, dy = k / 3 % 3 - 1, dz = k / 9 - 1;
                    var c = Look(all.SubView(other * grid.Cells, grid.Cells), grid, x + dx, y + dy, z + dz);
                    var facing = -Vec3<T>.Dot(own.Surface, c.Surface);
                    if (facing <= T.Zero || c.Opposite <= TReal.From(1e-4))
                        continue;
                    var (normal2, level2) = Level(c);
                    var n = normal1 - normal2;
                    n *= T.One / Length(n);
                    // 2つの平面の間のすき間。それぞれの平面から測った値の平均とする。
                    var apart = new Vec3<T>(TReal.From(dx), TReal.From(dy), TReal.From(dz));
                    var half = TReal.From(0.5);
                    var approach = Vec3<T>.Dot(c.Velocity - own.Velocity, n);
                    var gap = Vec3<T>.Dot(apart, normal1 - normal2) * half - level1 - level2 + approach * ahead;
                    var area = facing * half * (T.One / own.Opposite + T.One / c.Opposite);
                    var (s1, s2) = (Vec3<T>.Dot(n, stress1 * n), Vec3<T>.Dot(n, Stress(c, m2) * n));
                    var stress = (z2 * s1 + z1 * s2 + z1 * z2 * approach) / (z1 + z2) + gap * T.Min(z1 * m1.LongitudinalSpeed, z2 * m2.LongitudinalSpeed);
                    if (stress >= T.Zero)
                        continue;
                    var speed = (z1 * Vec3<T>.Dot(own.Velocity, n) + z2 * Vec3<T>.Dot(c.Velocity, n) + s2 - s1) / (z1 + z2);
                    push += n * (stress * area);
                    power += stress * area * speed;
                }
            }
        }
        all[index].Push = push;
        all[index].Power = power;
    }

    /// <summary>表面の外向きの単位法線と、格子の中心から表面までの距離。</summary>
    private static (Vec3<T> Normal, T Distance) Level(GprCell<T> c)
    {
        var half = TReal.From(0.5);
        var length = Length(c.Facing);
        if (length > T.Zero)
            return (c.Facing * (T.One / length), (c.Cut - half) / length);
        var n = c.Surface * (T.One / Length(c.Surface));
        return (n, (T.Abs(n.X) + T.Abs(n.Y) + T.Abs(n.Z)) * half);
    }

    /// <summary>表面の速度。表面にかかる力（真空なら 0、接触していれば相手の力）と、内部の応力の差から決まる。</summary>
    private static Vec3<T> SurfaceVelocity(GprCell<T> c, GprMaterial<T> material)
    {
        var area = Length(c.Surface);
        if (area < TReal.From(1e-3))
            return c.Velocity;
        var n = c.Surface * (T.One / area);
        var pull = c.Push * (T.One / area) - Stress(c, material) * n;
        var along = Vec3<T>.Dot(pull, n);
        return c.Velocity + (n * (along / material.LongitudinalSpeed) + (pull - n * along) * (T.One / material.ShearSpeed)) * (T.One / material.Density);
    }

    /// <summary>
    /// 物体がわずかしか占めない格子を、表面の内側の格子とまとめる。運動量、エネルギー、変形を隣と交換して速度をそろえる。
    /// </summary>
    /// <remarks>薄い層は軽く、小さな力の差でも速度が大きく変わって計算が壊れるため。交換なので、和は変わらない。</remarks>
    private static void MergeKernel(Index1D index, GprGrid grid, ArrayView<GprMaterial<T>> materials, ArrayView<GprCell<T>> all, ArrayView<GprState<T>> from, ArrayView<GprState<T>> to)
    {
        int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        var q = from[index];
        to[index] = q;
        if (q.Mass == T.Zero)
            return;
        var material = materials[body];
        var c = Divide(q, material);
        c.Facing = all[index].Facing;
        var states = from.SubView(body * grid.Cells, grid.Cells);
        var cells = all.SubView(body * grid.Cells, grid.Cells);
        for (var axis = 0; axis < 3; axis++)
        for (var side = -1; side <= 1; side += 2)
        {
            var at = Neighbor(grid, x, y, z, axis, side);
            // 鏡に映した自分とは、速度の向きが違っても交換しない。
            if (at < 0 || at == i || states[at].Mass == T.Zero)
                continue;
            var d = Divide(states[at], material);
            d.Facing = cells[at].Facing;
            var share = T.Max(Share(c, axis, side), Share(d, axis, -side));
            if (share == T.Zero)
                continue;
            var mass = share * c.Mass * d.Mass / (c.Mass + d.Mass);
            q.Momentum += (d.Velocity - c.Velocity) * mass;
            q.Energy += (d.Energy - c.Energy) * mass;
            q.Distortion += (d.Distortion + c.Distortion * -T.One) * mass;
        }
        to[index] = q;
    }

    /// <summary>薄い格子が、axis の方向の side の側の隣とまとまる割合。</summary>
    private static T Share(GprCell<T> c, int axis, int side)
    {
        var thin = T.One - c.Fill * TReal.From(10);
        if (thin <= T.Zero)
            return T.Zero;
        var length2 = Vec3<T>.Dot(c.Facing, c.Facing);
        if (length2 == T.Zero)
            return thin / TReal.From(6);
        var n = Component(c.Facing, axis);
        return n * TReal.From(side) < T.Zero ? thin * n * n / length2 : T.Zero;
    }

    /// <summary>axis に垂直な面のうち upper の側を、1ステップで通り抜ける厚さの中の質量の密度。格子の平均の密度を1とする。</summary>
    private static T Passing(GprCell<T> c, int axis, bool upper, T dt)
    {
        var n = Component(c.Facing, axis);
        var length2 = Vec3<T>.Dot(c.Facing, c.Facing);
        var part = length2 == T.Zero ? T.One : Plane.Slab<T, TReal>(T.Abs(n), T.Abs(Component(c.Facing, (axis + 1) % 3)), T.Abs(Component(c.Facing, (axis + 2) % 3)),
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

    /// <summary>物体の移動による変化を result に、力と速度の勾配を loads に求める。</summary>
    private static void AdvanceKernel(Index1D index, GprGrid grid, T dt, ArrayView<GprMaterial<T>> materials,
        ArrayView<GprCell<T>> all, ArrayView<GprState<T>> original, ArrayView<GprState<T>> result, ArrayView<GprLoad<T>> loads)
    {
        int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        var material = materials[body];
        var cells = all.SubView(body * grid.Cells, grid.Cells);
        var center = Read(cells, grid, x, y, z, 0, 0);
        var half = TReal.From(0.5);
        var rate = new GprState<T>();
        var load = new GprLoad<T>();
        for (var axis = 0; axis < 3; axis++)
        {
            var b = Read(cells, grid, x, y, z, axis, -1);
            var d = Read(cells, grid, x, y, z, axis, 1);
            if (center.Mass == T.Zero && b.Mass == T.Zero && d.Mass == T.Zero)
                continue;
            var a = Read(cells, grid, x, y, z, axis, -2);
            var e = Read(cells, grid, x, y, z, axis, 2);
            var (below, tBelow, vBelow) = Face(b, center, Extrapolate(a, b, center, half, axis, dt), Extrapolate(b, center, d, -half, axis, dt), axis, material);
            var (above, tAbove, vAbove) = Face(center, d, Extrapolate(b, center, d, half, axis, dt), Extrapolate(center, d, e, -half, axis, dt), axis, material);
            rate += below + above * -T.One;
            var area = (Lower: Aperture(b, center, axis), Upper: Aperture(center, d, axis));
            load.Force += tAbove * area.Upper - tBelow * area.Lower;
            load.Power += Vec3<T>.Dot(tAbove, vAbove) * area.Upper - Vec3<T>.Dot(tBelow, vBelow) * area.Lower;
            load.Gradient += Mat3<T>.Outer(vAbove * area.Upper - vBelow * area.Lower, Unit(axis));
        }
        // 表面にかかる力は、接触の力だけである。真空に面した表面では 0 になる。
        load.Force += center.Push;
        load.Power += center.Power;
        // 物体が占める領域の境界で速度を積分して、速度の勾配 ∇v を求める。
        load.Gradient += Mat3<T>.Outer(SurfaceVelocity(center, material), center.Surface);
        result[index] = original[index] + rate * dt;
        loads[index] = load;
    }

    /// <summary>
    /// 物体がわずかしか占めない格子で、力の余りを周りの格子へ配る分を求める（流束の再配分）。
    /// </summary>
    /// <remarks>
    /// 薄い層は軽く、力をそのまま受けると1ステップで速度が大きく変わって計算が壊れる。そこで周りの27格子の平均の加速度に寄せ、
    /// 余った力を質量に応じて周りへ配る。配るだけなので、運動量と全エネルギーの和は変わらない。
    /// Force と Power は配る量（質量あたり）、Gradient は周りの平均の勾配を表す。
    /// </remarks>
    private static void ShareKernel(Index1D index, GprGrid grid, ArrayView<GprCell<T>> all, ArrayView<GprLoad<T>> loads, ArrayView<GprLoad<T>> shares)
    {
        int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        shares[index] = new();
        var c = all[index];
        var keep = Hold(c);
        if (c.StartMass == T.Zero || keep >= T.One)
            return;
        var (cells, own) = (all.SubView(body * grid.Cells, grid.Cells), loads.SubView(body * grid.Cells, grid.Cells));
        var sum = new GprLoad<T>();
        var (mass, fill) = (T.Zero, T.Zero);
        for (var k = 0; k < 27; k++)
        {
            int px = x + k % 3 - 1, py = y + k / 3 % 3 - 1, pz = z + k / 9 - 1;
            var at = At(grid, px, py, pz);
            if (at < 0 || cells[at].StartMass == T.Zero)
                continue;
            var d = Reflect(own[at], grid, px, py, pz);
            sum.Force += d.Force;
            sum.Power += d.Power;
            sum.Gradient += d.Gradient;
            mass += cells[at].StartMass;
            fill += cells[at].Fill;
        }
        var load = loads[index];
        var part = (T.One - keep) / mass;
        shares[index] = new()
        {
            Force = (load.Force - sum.Force * (c.StartMass / mass)) * part,
            Power = (load.Power - sum.Power * (c.StartMass / mass)) * part,
            Gradient = sum.Gradient * (T.One / fill),
        };
    }

    /// <summary>力を自分で受け止める割合。格子の半分以上を占めていれば 1。</summary>
    private static T Hold(GprCell<T> c) => T.Min(T.One, c.Fill * TReal.From(2));

    /// <summary>力と変形を states に加える。</summary>
    private static void ApplyKernel(Index1D index, GprGrid grid, T dt, ArrayView<GprCell<T>> all, ArrayView<GprLoad<T>> loads, ArrayView<GprLoad<T>> shares, ArrayView<GprState<T>> states)
    {
        int body = index / grid.Cells, i = index % grid.Cells, x = i % grid.X, y = i / grid.X % grid.Y, z = i / (grid.X * grid.Y);
        var (c, q) = (all[index], states[index]);
        if (c.StartMass > T.Zero)
        {
            var (cells, given) = (all.SubView(body * grid.Cells, grid.Cells), shares.SubView(body * grid.Cells, grid.Cells));
            var (load, own) = (loads[index], shares[index]);
            var (force, power) = (load.Force, load.Power);
            var mass = T.Zero;
            for (var k = 0; k < 27; k++)
            {
                int px = x + k % 3 - 1, py = y + k / 3 % 3 - 1, pz = z + k / 9 - 1;
                var at = At(grid, px, py, pz);
                if (at < 0 || cells[at].StartMass == T.Zero)
                    continue;
                var d = Reflect(given[at], grid, px, py, pz);
                force += d.Force * c.StartMass;
                power += d.Power * c.StartMass;
                mass += cells[at].StartMass;
            }
            force -= own.Force * mass;
            power -= own.Power * mass;
            q.Momentum += force * dt;
            q.Energy += power * dt;
            // DA/Dt = −A ∇v。質量の出入りの後に残る分だけが変形する。
            var keep = Hold(c);
            var gradient = load.Gradient * (keep / c.Fill) + own.Gradient * (T.One - keep);
            q.Distortion += (gradient + c.Distortion * gradient) * (-dt * T.Max(T.Zero, T.Min(c.StartMass, q.Mass)));
        }
        // 物体が抜けた後に残る、丸め程度の質量は捨てる。
        states[index] = q.Mass > TReal.From(1e-6) ? q : new GprState<T>();
    }

    private static int At(GprGrid grid, int x, int y, int z)
    {
        int ix = Wrap(x, grid.X, grid.EdgeX), iy = Wrap(y, grid.Y, grid.EdgeY), iz = Wrap(z, grid.Z, grid.EdgeZ);
        return ix < 0 || iy < 0 || iz < 0 ? -1 : grid.Index(ix, iy, iz);
    }

    /// <summary>領域の外の位置 (x, y, z) にある時は、鏡に映した値。</summary>
    private static GprLoad<T> Reflect(GprLoad<T> q, GprGrid grid, int x, int y, int z)
    {
        var s = new Vec3<T>(grid.IsMirrored(0, x) ? -T.One : T.One, grid.IsMirrored(1, y) ? -T.One : T.One, grid.IsMirrored(2, z) ? -T.One : T.One);
        return new() { Force = Flip(q.Force, s), Power = q.Power, Gradient = Flip(q.Gradient, s) };
    }

    private static Vec3<T> Flip(Vec3<T> v, Vec3<T> s) => new(v.X * s.X, v.Y * s.Y, v.Z * s.Z);

    private static Mat3<T> Flip(Mat3<T> a, Vec3<T> s) => new()
    {
        M00 = a.M00, M01 = a.M01 * s.X * s.Y, M02 = a.M02 * s.X * s.Z,
        M10 = a.M10 * s.X * s.Y, M11 = a.M11, M12 = a.M12 * s.Y * s.Z,
        M20 = a.M20 * s.X * s.Z, M21 = a.M21 * s.Y * s.Z, M22 = a.M22,
    };

    private static Vec3<T> Unit(int axis) => new(axis == 0 ? T.One : T.Zero, axis == 1 ? T.One : T.Zero, axis == 2 ? T.One : T.Zero);
    private static T Component(Vec3<T> v, int axis) => axis == 0 ? v.X : axis == 1 ? v.Y : v.Z;

    /// <summary>axis の方向に offset だけ離れた格子。領域の外は、端の扱いに従って内側の格子から作る。</summary>
    private static GprCell<T> Read(ArrayView<GprCell<T>> cells, GprGrid grid, int x, int y, int z, int axis, int offset)
    {
        var at = Neighbor(grid, x, y, z, axis, offset);
        if (at < 0)
            return new();
        var c = cells[at];
        return grid.IsMirrored(axis, (axis == 0 ? x : axis == 1 ? y : z) + offset) ? Reflect(c, axis) : c;
    }

    /// <summary>位置 (x, y, z) の格子。領域の外は Read と同じく扱う。</summary>
    private static GprCell<T> Look(ArrayView<GprCell<T>> cells, GprGrid grid, int x, int y, int z)
    {
        var at = At(grid, x, y, z);
        if (at < 0)
            return new();
        var c = cells[at];
        if (grid.IsMirrored(0, x)) c = Reflect(c, 0);
        if (grid.IsMirrored(1, y)) c = Reflect(c, 1);
        if (grid.IsMirrored(2, z)) c = Reflect(c, 2);
        return c;
    }

    /// <summary>axis に垂直な鏡に映した格子。</summary>
    private static GprCell<T> Reflect(GprCell<T> c, int axis)
    {
        // 面に垂直な速度と、A の「垂直と平行が1つずつ」の成分は、鏡に映すと符号が変わる。
        var n = Unit(axis);
        var s = new Vec3<T>(T.One - n.X - n.X, T.One - n.Y - n.Y, T.One - n.Z - n.Z);
        c.Velocity = Flip(c.Velocity, s);
        c.Facing = Flip(c.Facing, s);
        c.Surface = Flip(c.Surface, s);
        c.Push = Flip(c.Push, s);
        c.Distortion = Flip(c.Distortion, s);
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
            if (Vec3<T>.Dot(c.Facing, c.Facing) > T.Zero || c.StartFill < TReal.From(0.5))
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
    /// 面を通って移る量と、面にかかる力（面積あたり）、面の速度。弾性波のリーマン問題を線形化して解く。
    /// </summary>
    /// <param name="lower">面の下側の格子の平均の値。</param>
    /// <param name="upper">面の上側の格子の平均の値。</param>
    /// <param name="l">面の位置での、下側の値。</param>
    /// <param name="r">面の位置での、上側の値。</param>
    private static (GprState<T> Flux, Vec3<T> Traction, Vec3<T> Velocity) Face(GprCell<T> lower, GprCell<T> upper, GprCell<T> l, GprCell<T> r, int axis, GprMaterial<T> material)
    {
        if (lower.Mass == T.Zero && upper.Mass == T.Zero)
            return (new(), new(), new());
        Vec3<T> velocity, traction = new();
        if (lower.Mass == T.Zero || upper.Mass == T.Zero)
            // 片側が真空なら力はかからず、表面が進む分だけ質量が移る。
            velocity = SurfaceVelocity(lower.Mass == T.Zero ? upper : lower, material);
        else
        {
            var normal = Unit(axis);
            var (tl, tr) = (Stress(l, material) * normal, Stress(r, material) * normal);
            var (pull, jump) = (tr - tl, r.Velocity - l.Velocity);
            var speeds = new Vec3<T>(material.ShearSpeed, material.ShearSpeed, material.ShearSpeed) + normal * (material.LongitudinalSpeed - material.ShearSpeed);
            var (half, density) = (TReal.From(0.5), material.Density);
            velocity = (l.Velocity + r.Velocity + new Vec3<T>(pull.X / speeds.X, pull.Y / speeds.Y, pull.Z / speeds.Z) * (T.One / density)) * half;
            traction = (tl + tr + new Vec3<T>(jump.X * speeds.X, jump.Y * speeds.Y, jump.Z * speeds.Z) * density) * half;
        }

        var through = Component(velocity, axis);
        var up = through >= T.Zero ? l : r;
        var mass = up.Mass * through;
        return (new() { Mass = mass, Momentum = up.Velocity * mass, Energy = up.Energy * mass, Distortion = up.Distortion * mass }, traction, velocity);
    }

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
