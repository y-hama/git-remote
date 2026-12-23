using System.Numerics;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Validation;

/// <summary>物体を表す粒子。長さは格子の幅、速さと質量は ContinuumUnits を1とする。</summary>
public struct MpmParticle<T> where T : unmanaged, INumber<T>
{
    public Vec3<T> Position, Velocity;
    /// <summary>粒子のまわりの速度の勾配（APIC）。</summary>
    public Mat3<T> Affine;
    /// <summary>変形勾配から単位行列を引いたもの。引いたまま持つと、小さな変形が FP32 の丸めで失われない。</summary>
    public Mat3<T> Displacement;
    /// <summary>粒子が受け持つ小さな立方体のうち、物体の内側にある割合。</summary>
    public T Fill;
    public int Body;
}

/// <summary>物体ごとの定数。</summary>
public struct MpmBody<T> where T : unmanaged, INumber<T>
{
    public T Lambda, Shear, ParticleMass, ParticleVolume;
    /// <summary>摩擦係数の平方根。触れた2つの物体の値を掛けて使う。</summary>
    public T Grip;
}

/// <summary>計算領域の大きさと端の扱い。</summary>
public struct MpmGrid
{
    public int X, Y, Z;
    public Edge EdgeX, EdgeY, EdgeZ;

    public readonly int Nodes => X * Y * Z;
    public readonly int Index(int x, int y, int z) => (z * Y + y) * X + x;

    /// <summary>領域の外の格子点を、対称面や周期に従って内側の格子点へ移す。Sign は速度のその成分に掛ける符号。</summary>
    public static (int Index, int Sign) Fold(int i, int size, Edge edge)
    {
        if (edge == Edge.Mirror && i < 0) return (-i, -1);
        if (edge == Edge.Periodic) return (i < 0 ? i + size : i >= size ? i - size : i, 1);
        return (i, 1);
    }
}

/// <summary>
/// 検証用の古典ソルバ（MLS-MPM）。ニュートン力学の Neo-Hookean 弾性体を、GPR とは独立に解く。
/// 物体ごとに別の速度場を持ち、触れて近づく時だけ力を及ぼし合う。
/// 剛体は、格子点の速度をその表面の速度に合わせる相手とする。
/// </summary>
/// <remarks>
/// 粒子から格子への合計は固定小数点の整数で行う。加える順序によらず同じ値になり、結果が再現する。運動量も丸めでずれない。
/// </remarks>
public sealed class MpmSolver<T, TReal> : IContinuumSolver where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
{
    private const double FixedPoint = 1L << 40;
    /// <summary>1辺に並べる粒子の数。</summary>
    private const int PerCell = 2;

    private readonly Accelerator accelerator;
    private readonly MpmGrid grid;
    private readonly ContinuumUnits units;
    private readonly int bodyCount;
    private readonly MemoryBuffer1D<MpmParticle<T>, Stride1D.Dense> particles;
    private readonly MemoryBuffer1D<MpmBody<T>, Stride1D.Dense> bodies;
    private readonly MemoryBuffer1D<long, Stride1D.Dense> sums;
    private readonly MemoryBuffer1D<Vec3<T>, Stride1D.Dense> velocities;
    private readonly T step;
    private readonly Action<Index1D, MpmGrid, T, ArrayView<MpmParticle<T>>, ArrayView<MpmBody<T>>, ArrayView<long>> toGrid;
    private readonly Action<Index1D, MpmGrid, Contacts, ArrayView<PullField<T>>, ArrayView<long>, ArrayView<MpmBody<T>>, ArrayView<Obstacle<T>>, ArrayView<T>, ArrayView<long>, ArrayView<Vec3<T>>> updateGrid;
    private readonly ObstacleBuffer<T, TReal> obstacles;
    private readonly MemoryBuffer1D<PullField<T>, Stride1D.Dense> pulls;
    private readonly bool rough;

    /// <param name="Time">1ステップの長さ。</param>
    public readonly record struct Contacts(int Bodies, int Obstacles, T Time);
    private readonly Action<Index1D, MpmGrid, T, ArrayView<Vec3<T>>, ArrayView<MpmParticle<T>>> toParticles;

    /// <param name="courant">最も速い弾性波が1ステップに進む距離。格子の幅を1とする。</param>
    public MpmSolver(Accelerator accelerator, ContinuumGrid domain, IReadOnlyList<ContinuumBody> initial, double courant = 0.4, Vector3D gravity = default, IObstacles? obstacles = null)
        : this(accelerator, domain, [.. initial.Select(b => b.Material)], ContinuumUnits.For(domain, initial),
            [.. initial.SelectMany((b, i) => Fill(b, i, domain, ContinuumUnits.For(domain, initial)))], courant, [.. initial.Select(b => b.Contact.Friction)], gravity,
            new(accelerator, ContinuumUnits.For(domain, initial), obstacles, Vector3D.Zero, new Vector3D(domain.X, domain.Y, domain.Z) * domain.CellSize))
    {
    }

    /// <summary>途中の粒子から始める。obstacles はこのソルバが破棄する。</summary>
    public MpmSolver(Accelerator accelerator, ContinuumGrid domain, IReadOnlyList<ElasticMaterial> kinds, ContinuumUnits units, MpmParticle<T>[] points, double courant,
        IReadOnlyList<double> friction, Vector3D gravity, ObstacleBuffer<T, TReal> obstacles)
    {
        this.obstacles = obstacles;
        pulls = accelerator.Allocate1D(kinds.Select(_ => PullField<T>.From<TReal>(units, gravity)).ToArray());
        rough = friction.Count(f => f > 0) > 1;
        this.accelerator = accelerator;
        grid = new() { X = domain.X, Y = domain.Y, Z = domain.Z, EdgeX = domain.EdgeX, EdgeY = domain.EdgeY, EdgeZ = domain.EdgeZ };
        this.units = units;
        bodyCount = kinds.Count;
        TimeStep = courant * units.Time;
        step = TReal.From(courant);
        particles = accelerator.Allocate1D(points);
        const double volume = 1.0 / (PerCell * PerCell * PerCell);
        bodies = accelerator.Allocate1D(kinds.Select((k, i) => new MpmBody<T>
        {
            Lambda = TReal.From(k.Lambda / units.Stress), Shear = TReal.From(k.Shear / units.Stress),
            ParticleVolume = TReal.From(volume), ParticleMass = TReal.From(volume * k.Density / units.Density),
            Grip = TReal.From(Math.Sqrt(friction[i])),
        }).ToArray());
        sums = accelerator.Allocate1D<long>((long)grid.Nodes * bodyCount * Channels);
        velocities = accelerator.Allocate1D<Vec3<T>>((long)grid.Nodes * bodyCount);
        toGrid = accelerator.LoadAutoGroupedStreamKernel<Index1D, MpmGrid, T, ArrayView<MpmParticle<T>>, ArrayView<MpmBody<T>>, ArrayView<long>>(ToGridKernel);
        updateGrid = accelerator.LoadAutoGroupedStreamKernel<Index1D, MpmGrid, Contacts, ArrayView<PullField<T>>, ArrayView<long>, ArrayView<MpmBody<T>>, ArrayView<Obstacle<T>>, ArrayView<T>, ArrayView<long>, ArrayView<Vec3<T>>>(UpdateGridKernel);
        toParticles = accelerator.LoadAutoGroupedStreamKernel<Index1D, MpmGrid, T, ArrayView<Vec3<T>>, ArrayView<MpmParticle<T>>>(ToParticlesKernel);
    }

    /// <summary>1ステップの時間と、時刻0からの時間 [s]。</summary>
    public double TimeStep { get; }
    public double Time { get; private set; }
    /// <summary>摩擦で熱になったエネルギー [J]。</summary>
    public double Heat => obstacles.Heat;
    public long Steps { get; private set; }
    public int ParticleCount => (int)particles.Length;

    public void Step(int count = 1) => Step(count, 1);

    /// <summary>これからのステップでの、物体ごとの重力（一様な重力と、他の物体の引力の和）を決める。</summary>
    public void Pull(PullField<T>[] fields) => pulls.CopyFromCPU(fields);

    /// <param name="fraction">1ステップの長さ。TimeStep を1とする。剛体は動かさない。</param>
    public void Step(int count, double fraction)
    {
        var step = TReal.From(fraction) * this.step;
        for (var i = 0; i < count; i++)
        {
            obstacles.Send();
            sums.MemSetToZero();
            toGrid((int)particles.Length, grid, step, particles.View, bodies.View, sums.View);
            updateGrid(grid.Nodes, grid, new(bodyCount, obstacles.Count, step), pulls.View, sums.View, bodies.View, obstacles.View, obstacles.Samples, obstacles.Sums, velocities.View);
            if (obstacles.Count > 0 || rough)
                obstacles.React();
            toParticles((int)particles.Length, grid, step, velocities.View, particles.View);
            Steps++;
            Time += TimeStep * fraction;
        }
        accelerator.Synchronize();
    }

    public MpmParticle<T>[] Particles() => particles.GetAsArray1D();

    public IEnumerable<MaterialSample> Samples()
    {
        var mass = bodies.GetAsArray1D().Select(b => TReal.ToDouble(b.ParticleMass) * units.Mass).ToArray();
        var volume = Math.Pow(units.Length / PerCell, 3);
        return Particles().Select(p => new MaterialSample(p.Body, mass[p.Body] * TReal.ToDouble(p.Fill),
            volume * TReal.ToDouble(p.Fill * (T.One + p.Displacement.DeterminantMinusOne())), ToVector(p.Position) * units.Length, ToVector(p.Velocity) * units.Speed));
    }

    /// <summary>物体ごとの保存量。粒子の番号順に FP64 で合計する。</summary>
    public ConservedTotals[] Totals()
    {
        var result = new ConservedTotals[bodyCount];
        var constants = bodies.GetAsArray1D();
        foreach (var p in Particles())
        {
            var b = constants[p.Body];
            var fill = TReal.ToDouble(p.Fill);
            var m = fill * TReal.ToDouble(b.ParticleMass) * units.Mass;
            var x = ToVector(p.Position) * units.Length;
            var v = ToVector(p.Velocity) * units.Speed;
            // APIC の粒子は、まわりの速度の勾配の分の運動も持つ。重み関数の広がりは格子の幅の2乗の 1/4。
            var a = p.Affine;
            var spin = new Vector3D(TReal.ToDouble(a.M21 - a.M12), TReal.ToDouble(a.M02 - a.M20), TReal.ToDouble(a.M10 - a.M01)) * (m * units.Length * units.Speed / 4);
            var local = TReal.ToDouble((a * a.Transposed()).Trace()) * units.Speed * units.Speed / 4;
            var (dj, strain) = (TReal.ToDouble(p.Displacement.DeterminantMinusOne()), TReal.ToDouble(Strain(p.Displacement).Trace()));
            // W = μ/2 (tr B − 3) − μ ln J + λ/4 (J² − 1 − 2 ln J)。応力 μ(B − I) + λ/2 (J² − 1) I に対応する。
            var energy = TReal.ToDouble(b.Shear) * (strain / 2 - Math.Log(1 + dj)) + TReal.ToDouble(b.Lambda) * (dj * (2 + dj) / 4 - Math.Log(1 + dj) / 2);
            result[p.Body] += new ConservedTotals(m, v * m, Vector3D.Cross(x, v) * m + spin,
                m * (Vector3D.Dot(v, v) + local) / 2, energy * fill * TReal.ToDouble(b.ParticleVolume) * units.Stress * Math.Pow(units.Length, 3));
        }
        return result;
    }

    public void Dispose()
    {
        particles.Dispose();
        pulls.Dispose();
        bodies.Dispose();
        sums.Dispose();
        velocities.Dispose();
        obstacles.Dispose();
    }

    private static Vector3D ToVector(Vec3<T> v) => new(TReal.ToDouble(v.X), TReal.ToDouble(v.Y), TReal.ToDouble(v.Z));

    /// <summary>物体のうち、領域の中にある部分を粒子に分ける。</summary>
    public static IEnumerable<MpmParticle<T>> Fill(ContinuumBody body, int index, ContinuumGrid domain, ContinuumUnits units)
    {
        var h = units.Length;
        (int From, int To) Range(double min, double max, int size) => (Math.Max(0, (int)Math.Floor(min / h * PerCell)), Math.Min(size * PerCell, (int)Math.Ceiling(max / h * PerCell)));
        var (rx, ry, rz) = (Range(body.Min.X, body.Max.X, domain.X), Range(body.Min.Y, body.Max.Y, domain.Y), Range(body.Min.Z, body.Max.Z, domain.Z));
        for (var k = rz.From; k < rz.To; k++)
        for (var j = ry.From; j < ry.To; j++)
        for (var i = rx.From; i < rx.To; i++)
        {
            // 中心が内側かどうかだけで粒子を置くと、曲面が半格子の階段になる。格子の幅ほどのへこみしか生じない衝突では、
            // 触れる時刻も硬さもずれるため、表面の粒子は内側にある割合だけの質量を持たせ、その重心に置く。
            var (center, fill) = body.Share(new Vector3D(i, j, k) * (h / PerCell), h / PerCell);
            if (fill == 0)
                continue;
            var p = center * (1 / h);
            var v = body.Velocity(center) * (1 / units.Speed);
            yield return new()
            {
                Position = new(TReal.From(p.X), TReal.From(p.Y), TReal.From(p.Z)),
                Velocity = new(TReal.From(v.X), TReal.From(v.Y), TReal.From(v.Z)),
                Fill = TReal.From(fill),
                Body = index,
            };
        }
    }

    // 格子点ごとの合計: 質量、体積、運動量の3成分。
    private const int Channels = 5;

    /// <summary>B − I = H + Hᵀ + H Hᵀ（H は変形勾配 − I、B は左コーシー・グリーン変形）。</summary>
    private static Mat3<T> Strain(Mat3<T> h) => h + h.Transposed() + h * h.Transposed();

    /// <summary>粒子の下側の格子点と、2次の重み関数の値。Offset は粒子から中央の格子点までの距離。</summary>
    private static (int Base, T W0, T W1, T W2, T Offset) Weights(T x)
    {
        var half = TReal.From(0.5);
        // 対称面をわずかに越えた粒子でも正しい格子点を選ぶよう、正の数にずらしてから切り捨てる。
        var center = TReal.ToInt(x + half + TReal.From(8)) - 8;
        var d = x - TReal.From(center);
        return (center - 1, half * (half - d) * (half - d), TReal.From(0.75) - d * d, half * (half + d) * (half + d), -d);
    }

    private static T Pick(int i, T a, T b, T c) => i == 0 ? a : i == 1 ? b : c;

    private static void ToGridKernel(Index1D index, MpmGrid grid, T dt, ArrayView<MpmParticle<T>> particles, ArrayView<MpmBody<T>> bodies, ArrayView<long> sums)
    {
        var p = particles[index];
        var body = bodies[p.Body];
        body.ParticleMass *= p.Fill;
        body.ParticleVolume *= p.Fill;
        var dj = p.Displacement.DeterminantMinusOne();
        var pressure = body.Lambda * TReal.From(0.5) * dj * (TReal.From(2) + dj);
        var stress = (Strain(p.Displacement) * body.Shear).PlusDiagonal(pressure);
        // 重み関数の性質から、力も速度の勾配と同じ形で格子に配れる（MLS-MPM）。
        var affine = p.Affine * body.ParticleMass + stress * (TReal.From(-4) * dt * body.ParticleVolume);
        var volume = body.ParticleVolume * (T.One + dj);
        var scale = TReal.From(FixedPoint);
        var (ix, x0, x1, x2, ox) = Weights(p.Position.X);
        var (iy, y0, y1, y2, oy) = Weights(p.Position.Y);
        var (iz, z0, z1, z2, oz) = Weights(p.Position.Z);
        for (var k = 0; k < 3; k++)
        for (var j = 0; j < 3; j++)
        for (var i = 0; i < 3; i++)
        {
            var w = Pick(i, x0, x1, x2) * Pick(j, y0, y1, y2) * Pick(k, z0, z1, z2) * scale;
            var d = new Vec3<T>(ox + TReal.From(i - 1), oy + TReal.From(j - 1), oz + TReal.From(k - 1));
            var momentum = (p.Velocity * body.ParticleMass + affine * d) * w;
            var (x, sx) = MpmGrid.Fold(ix + i, grid.X, grid.EdgeX);
            var (y, sy) = MpmGrid.Fold(iy + j, grid.Y, grid.EdgeY);
            var (z, sz) = MpmGrid.Fold(iz + k, grid.Z, grid.EdgeZ);
            var at = (p.Body * grid.Nodes + grid.Index(x, y, z)) * Channels;
            Atomic.Add(ref sums[at], TReal.ToLong(body.ParticleMass * w));
            Atomic.Add(ref sums[at + 1], TReal.ToLong(volume * w));
            Atomic.Add(ref sums[at + 2], TReal.ToLong(momentum.X) * sx);
            Atomic.Add(ref sums[at + 3], TReal.ToLong(momentum.Y) * sy);
            Atomic.Add(ref sums[at + 4], TReal.ToLong(momentum.Z) * sz);
        }
    }

    private static T Volume(MpmGrid grid, ArrayView<long> sums, int body, int x, int y, int z)
    {
        (x, _) = MpmGrid.Fold(x, grid.X, grid.EdgeX);
        (y, _) = MpmGrid.Fold(y, grid.Y, grid.EdgeY);
        (z, _) = MpmGrid.Fold(z, grid.Z, grid.EdgeZ);
        if (x < 0 || y < 0 || z < 0 || x >= grid.X || y >= grid.Y || z >= grid.Z)
            return T.Zero;
        var value = TReal.From(sums[(body * grid.Nodes + grid.Index(x, y, z)) * Channels + 1]) * TReal.From(1 / FixedPoint);
        // 対称面の上の格子点には片側の分しか集まらないため、反対側の分を足す。
        if (grid.EdgeX == Edge.Mirror && x == 0) value += value;
        if (grid.EdgeY == Edge.Mirror && y == 0) value += value;
        if (grid.EdgeZ == Edge.Mirror && z == 0) value += value;
        return value;
    }

    private static Vec3<T> Momentum(ArrayView<long> sums, int at) =>
        new Vec3<T>(TReal.From(sums[at + 2]), TReal.From(sums[at + 3]), TReal.From(sums[at + 4])) * TReal.From(1 / FixedPoint);

    private static void UpdateGridKernel(Index1D index, MpmGrid grid, Contacts range, ArrayView<PullField<T>> pulls, ArrayView<long> sums, ArrayView<MpmBody<T>> bodies,
        ArrayView<Obstacle<T>> obstacles, ArrayView<T> samples, ArrayView<long> reactions, ArrayView<Vec3<T>> velocities)
    {
        int node = index, x = node % grid.X, y = node / grid.X % grid.Y, z = node / (grid.X * grid.Y);
        for (var b = 0; b < range.Bodies; b++)
        {
            var at = (b * grid.Nodes + node) * Channels;
            var v = new Vec3<T>();
            if (sums[at] > 0)
                v = Momentum(sums, at) * (T.One / (TReal.From(sums[at]) * TReal.From(1 / FixedPoint))) + pulls[b].At(new(TReal.From(x), TReal.From(y), TReal.From(z))) * range.Time;
            if (grid.EdgeX == Edge.Mirror && x == 0) v.X = T.Zero;
            if (grid.EdgeY == Edge.Mirror && y == 0) v.Y = T.Zero;
            if (grid.EdgeZ == Edge.Mirror && z == 0) v.Z = T.Zero;
            velocities[b * grid.Nodes + node] = v;
        }
        for (var a = 0; a < range.Bodies; a++)
        for (var b = a + 1; b < range.Bodies; b++)
            Contact(grid, node, x, y, z, a, b, bodies[a].Grip * bodies[b].Grip, sums, range.Obstacles, reactions, velocities);
        for (var b = 0; b < range.Bodies; b++)
        for (var o = 0; o < range.Obstacles; o++)
            Touch(grid, node, x, y, z, b, bodies[b].Grip, o, range.Obstacles, sums, obstacles, samples, reactions, velocities);
    }

    /// <summary>
    /// 2つの物体が重なろうとする格子点で、近づく速さだけを打ち消す。運動量の和は変えない。
    /// 重み関数は表面の外まで広がるため、同じ格子点にあるだけでは触れたとみなさず、体積の和が格子の体積に達した時に触れたとする。
    /// </summary>
    private static void Contact(MpmGrid grid, int node, int x, int y, int z, int a, int b, T friction, ArrayView<long> sums, int obstacles, ArrayView<long> reactions, ArrayView<Vec3<T>> velocities)
    {
        int atA = (a * grid.Nodes + node) * Channels, atB = (b * grid.Nodes + node) * Channels;
        if (sums[atA] <= 0 || sums[atB] <= 0 || Volume(grid, sums, a, x, y, z) + Volume(grid, sums, b, x, y, z) < T.One)
            return;
        // a から b へ向かう向き。体積の差の勾配から求める。
        var n = new Vec3<T>(
            Difference(grid, sums, a, b, x - 1, y, z) - Difference(grid, sums, a, b, x + 1, y, z),
            Difference(grid, sums, a, b, x, y - 1, z) - Difference(grid, sums, a, b, x, y + 1, z),
            Difference(grid, sums, a, b, x, y, z - 1) - Difference(grid, sums, a, b, x, y, z + 1));
        var length = TReal.Sqrt(Vec3<T>.Dot(n, n));
        if (length <= T.Zero)
            return;
        n *= T.One / length;
        var (va, vb) = (velocities[a * grid.Nodes + node], velocities[b * grid.Nodes + node]);
        var approach = Vec3<T>.Dot(va - vb, n);
        if (approach <= T.Zero)
            return;
        var (ma, mb) = (TReal.From(sums[atA]), TReal.From(sums[atB]));
        // 摩擦は、沿う向きの速度の差を、垂直な力積 × 摩擦係数の範囲で打ち消す。
        var along = va - vb - n * approach;
        var speed = TReal.Sqrt(Vec3<T>.Dot(along, along));
        var stop = speed > T.Zero ? T.Min(T.One, friction * approach / speed) : T.Zero;
        var change = n * approach + along * stop;
        velocities[a * grid.Nodes + node] = va - change * (mb / (ma + mb));
        velocities[b * grid.Nodes + node] = vb + change * (ma / (ma + mb));
        if (stop > T.Zero)
            ObstacleBuffer<T, TReal>.AddHeat(reactions, obstacles, ma * mb / (ma + mb) * TReal.From(1 / FixedPoint) * speed * speed * stop * (T.One - stop * TReal.From(0.5)));
    }

    /// <summary>
    /// 剛体に触れた格子点で、近づく速さを打ち消し、摩擦で沿う速さを減らす。
    /// 剛体が格子点のまわりを占める割合も、物体と同じ重み関数で数え、体積の和が格子の体積に達した時に触れたとする。
    /// </summary>
    private static void Touch(MpmGrid grid, int node, int x, int y, int z, int body, T grip, int o, int count, ArrayView<long> sums, ArrayView<Obstacle<T>> obstacles, ArrayView<T> samples,
        ArrayView<long> reactions, ArrayView<Vec3<T>> velocities)
    {
        var at = (body * grid.Nodes + node) * Channels;
        if (sums[at] <= 0)
            return;
        var solid = obstacles[o];
        var p = new Vec3<T>(TReal.From(x), TReal.From(y), TReal.From(z));
        var (distance, n) = ObstacleDistance<T, TReal>.Look(solid, p, samples);
        if (distance > TReal.From(1.5) || Volume(grid, sums, body, x, y, z) + Covered(-distance) < T.One)
            return;
        var v = velocities[body * grid.Nodes + node];
        var slip = solid.VelocityAt(p) - v;
        var approach = Vec3<T>.Dot(slip, n);
        if (approach <= T.Zero)
            return;
        var along = slip - n * approach;
        var speed = TReal.Sqrt(Vec3<T>.Dot(along, along));
        var stop = speed > T.Zero ? T.Min(T.One, grip * TReal.Sqrt(solid.Friction) * approach / speed) : T.Zero;
        var change = n * approach + along * stop;
        velocities[body * grid.Nodes + node] = v + change;
        var mass = TReal.From(sums[at]) * TReal.From(1 / FixedPoint);
        ObstacleBuffer<T, TReal>.Add(reactions, o, p - solid.Center, change * -mass);
        ObstacleBuffer<T, TReal>.AddHeat(reactions, count, mass * speed * speed * stop * (T.One - stop * TReal.From(0.5)));
    }

    /// <summary>表面から depth だけ内側にある格子点のまわりを、平らな物体が占める割合（2次の重み関数の積分）。</summary>
    private static T Covered(T depth)
    {
        var (half, edge) = (TReal.From(0.5), TReal.From(1.5));
        if (depth >= edge)
            return T.One;
        if (depth <= -edge)
            return T.Zero;
        var rest = edge - T.Abs(depth);
        var small = rest * rest * rest / TReal.From(6);
        if (T.Abs(depth) <= half)
            return half + depth * TReal.From(0.75) - depth * depth * depth / TReal.From(3);
        return depth > T.Zero ? T.One - small : small;
    }

    private static T Difference(MpmGrid grid, ArrayView<long> sums, int a, int b, int x, int y, int z) =>
        Volume(grid, sums, a, x, y, z) - Volume(grid, sums, b, x, y, z);

    private static void ToParticlesKernel(Index1D index, MpmGrid grid, T dt, ArrayView<Vec3<T>> velocities, ArrayView<MpmParticle<T>> particles)
    {
        var p = particles[index];
        var velocity = new Vec3<T>();
        var affine = new Mat3<T>();
        var (ix, x0, x1, x2, ox) = Weights(p.Position.X);
        var (iy, y0, y1, y2, oy) = Weights(p.Position.Y);
        var (iz, z0, z1, z2, oz) = Weights(p.Position.Z);
        for (var k = 0; k < 3; k++)
        for (var j = 0; j < 3; j++)
        for (var i = 0; i < 3; i++)
        {
            var w = Pick(i, x0, x1, x2) * Pick(j, y0, y1, y2) * Pick(k, z0, z1, z2);
            var d = new Vec3<T>(ox + TReal.From(i - 1), oy + TReal.From(j - 1), oz + TReal.From(k - 1));
            var (x, sx) = MpmGrid.Fold(ix + i, grid.X, grid.EdgeX);
            var (y, sy) = MpmGrid.Fold(iy + j, grid.Y, grid.EdgeY);
            var (z, sz) = MpmGrid.Fold(iz + k, grid.Z, grid.EdgeZ);
            var v = velocities[p.Body * grid.Nodes + grid.Index(x, y, z)];
            v = new Vec3<T>(v.X * TReal.From(sx), v.Y * TReal.From(sy), v.Z * TReal.From(sz)) * w;
            velocity += v;
            affine += Mat3<T>.Outer(v, d);
        }
        affine *= TReal.From(4);
        p.Velocity = velocity;
        p.Affine = affine;
        p.Displacement += (affine + affine * p.Displacement) * dt;
        p.Position += velocity * dt;
        p.Position.X = Wrap(p.Position.X, grid.X, grid.EdgeX);
        p.Position.Y = Wrap(p.Position.Y, grid.Y, grid.EdgeY);
        p.Position.Z = Wrap(p.Position.Z, grid.Z, grid.EdgeZ);
        particles[index] = p;
    }

    private static T Wrap(T x, int size, Edge edge)
    {
        if (edge != Edge.Periodic)
            return x;
        var length = TReal.From(size);
        return x < T.Zero ? x + length : x >= length ? x - length : x;
    }
}
