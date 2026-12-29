using System.Numerics;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>距離を求める式の種類。Sampled は、格子の上に持った距離を補間する。</summary>
public enum SolidKind { Sphere, Box, Cylinder, Cone, Torus, Sampled }

/// <summary>格子の上に持った、表面までの符号付きの距離 [m]。Low は最初の点の位置で、Spacing は点の間隔。</summary>
public sealed record DistanceSamples(Vector3D Low, double Spacing, int X, int Y, int Z, float[] Values);

/// <summary>弾性体が触れる剛体の、変わらない性質（SI 単位）。</summary>
/// <param name="Size">Box は辺の半分、Sphere は (半径)、Cylinder と Cone は (半径, 高さの半分)、Torus は (中心の円の半径, 管の半径)。</param>
/// <param name="Radius">形の原点を中心として、形を囲む球の半径。</param>
/// <param name="Contact">接触の性質（摩擦と材質）。</param>
public sealed record ObstacleForm(SolidKind Kind, Vector3D Size, double Radius, ContactRule Contact, DistanceSamples? Samples = null)
{
    /// <summary>形の座標の点 p から表面までの、おおよその距離。Sampled では、囲む球までの距離。</summary>
    public double Distance(Vector3D p) => Kind == SolidKind.Sampled ? p.Length - Radius
        : ObstacleDistance<double, Fp64>.Look(new() { Kind = (int)Kind, Size = new(Size.X, Size.Y, Size.Z), Axes = new() { M00 = 1, M11 = 1, M22 = 1 } }, new(p.X, p.Y, p.Z), default).Distance;
}

/// <summary>剛体の、今の置き方と動き。Velocity は形の原点の速度。</summary>
public readonly record struct ObstacleState(Pose Pose, Vector3D Velocity, Vector3D Angular);

/// <summary>弾性体から見た剛体の集まり。動きは剛体のソルバが解く。</summary>
public interface IObstacles
{
    IReadOnlyList<ObstacleForm> Forms { get; }
    ObstacleState State(int index);
    /// <summary>今あるか。無い間は、何にも触れない。</summary>
    bool Present(int index) => true;
    /// <summary>力積と、点 at のまわりの角力積を加える。</summary>
    void Push(int index, Vector3D impulse, Vector3D at, Vector3D turn);
    /// <summary>剛体を time だけ進める。</summary>
    void Advance(double time);
    /// <summary>弾性体と引き合う剛体の、今の状態。まとまって動く物体は1つに数え、動かない物体は含まない。</summary>
    IReadOnlyList<Attractor> Attractors() => [];

    /// <summary>引力、電気の力、衝突の速さを追うために、弾性体の時間刻みに課す上限 [s]。</summary>
    double LongestStep => double.PositiveInfinity;
    /// <summary>電気や磁気の力が、弾性体に働くか。</summary>
    bool Reaches => false;
    /// <summary>弾性体の、次に Advance を終えた時の置き方と動き。電気と磁気の力を求めるため。</summary>
    void Place(int soft, Vector3D center, QuaternionD turn, Vector3D velocity, Vector3D angular)
    {
    }
    /// <summary>弾性体が、これからの1ステップに受ける電気と磁気の力と、重心のまわりのモーメント。</summary>
    (Vector3D Force, Vector3D Moment) Remote(int soft) => default;
}

/// <summary>カーネルに渡す剛体。長さは格子の幅、速さは ContinuumUnits を1とする。</summary>
public struct Obstacle<T> where T : unmanaged, INumber<T>
{
    public int Kind;
    /// <summary>IObstacles での番号。</summary>
    public int Id;
    /// <summary>摩擦係数。物体の組の値を使わないソルバが読む。</summary>
    public T Friction;
    public Vec3<T> Size, Center, Velocity, Angular;
    /// <summary>形の座標から、領域の座標への回転。</summary>
    public Mat3<T> Axes;
    /// <summary>距離を持つ格子の、最初の番号、大きさ、最初の点、間隔の逆数。</summary>
    public int First, X, Y, Z;
    public Vec3<T> Low;
    public T Density;

    public readonly Vec3<T> VelocityAt(Vec3<T> p) => Velocity + Vec3<T>.Cross(Angular, p - Center);
}

/// <summary>剛体までの距離。</summary>
public static class ObstacleDistance<T, TReal> where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
{
    private static T Far => TReal.From(1e6);
    private static T Length(T a, T b) => TReal.Sqrt(a * a + b * b);
    private static T Sign(T a) => a < T.Zero ? -T.One : T.One;

    /// <summary>点 p から表面までの符号付きの距離（外側が正）と、外向きの単位法線。</summary>
    public static (T Distance, Vec3<T> Normal) Look(Obstacle<T> o, Vec3<T> p, ArrayView<T> samples)
    {
        var q = o.Axes.Transposed() * (p - o.Center);
        var (d, n) = o.Kind == (int)SolidKind.Box ? Box(o.Size, q)
            : o.Kind == (int)SolidKind.Sampled ? Sampled(o, q, samples) : Round(o, q);
        return (d, o.Axes * n);
    }

    private static (T, Vec3<T>) Box(Vec3<T> half, Vec3<T> p)
    {
        T x = T.Abs(p.X) - half.X, y = T.Abs(p.Y) - half.Y, z = T.Abs(p.Z) - half.Z;
        if (x <= T.Zero && y <= T.Zero && z <= T.Zero)
        {
            if (x >= y && x >= z)
                return (x, new(Sign(p.X), T.Zero, T.Zero));
            return y >= z ? (y, new(T.Zero, Sign(p.Y), T.Zero)) : (z, new(T.Zero, T.Zero, Sign(p.Z)));
        }
        var (a, b, c) = (T.Max(x, T.Zero), T.Max(y, T.Zero), T.Max(z, T.Zero));
        var d = TReal.Sqrt(a * a + b * b + c * c);
        return (d, new(Sign(p.X) * a / d, Sign(p.Y) * b / d, Sign(p.Z) * c / d));
    }

    /// <summary>Z 軸のまわりに回して作る形。軸からの距離 q と高さ z の平面で考える。</summary>
    private static (T, Vec3<T>) Round(Obstacle<T> o, Vec3<T> p)
    {
        var q = Length(p.X, p.Y);
        var (sx, sy) = q > T.Zero ? (p.X / q, p.Y / q) : (T.One, T.Zero);
        var (r, h) = (o.Size.X, o.Size.Y);
        T d, nq, nz;
        if (o.Kind == (int)SolidKind.Sphere || o.Kind == (int)SolidKind.Torus)
        {
            var (a, minor) = o.Kind == (int)SolidKind.Sphere ? (q, r) : (q - r, h);
            var l = Length(a, p.Z);
            (nq, nz) = l > T.Zero ? (a / l, p.Z / l) : (T.Zero, T.One);
            d = l - minor;
        }
        else if (o.Kind == (int)SolidKind.Cylinder)
        {
            T a = q - r, b = T.Abs(p.Z) - h, up = Sign(p.Z);
            if (a <= T.Zero && b <= T.Zero)
                (d, nq, nz) = a >= b ? (a, T.One, T.Zero) : (b, T.Zero, up);
            else
            {
                var (u, w) = (T.Max(a, T.Zero), T.Max(b, T.Zero));
                d = Length(u, w);
                (nq, nz) = (u / d, up * w / d);
            }
        }
        else
        {
            var two = T.One + T.One;
            var slant = Length(r, two * h);
            var (cos, sin) = (two * h / slant, r / slant);
            T below = -h - p.Z, off = q * cos + (p.Z - h) * sin;
            if (below <= T.Zero && off <= T.Zero)
                (d, nq, nz) = below >= off ? (below, T.Zero, -T.One) : (off, cos, sin);
            else
            {
                T bx = q - T.Min(q, r), bz = p.Z + h;
                var t = T.Max(T.Zero, T.Min(slant, (r - q) * sin + (p.Z + h) * cos));
                T ax = q - (r - t * sin), az = p.Z - (t * cos - h);
                var bottom = below > T.Zero && bx * bx + bz * bz <= ax * ax + az * az;
                var (x, z) = bottom ? (bx, bz) : (ax, az);
                d = Length(x, z);
                (nq, nz) = d > T.Zero ? (x / d, z / d) : (cos, sin);
            }
        }
        return (d, new(sx * nq, sy * nq, nz));
    }

    private static (T, Vec3<T>) Sampled(Obstacle<T> o, Vec3<T> p, ArrayView<T> samples)
    {
        var q = (p - o.Low) * o.Density;
        var d = At(o, q, samples);
        if (d >= Far)
            return (Far, new(T.Zero, T.Zero, T.One));
        var half = TReal.From(0.5);
        var n = new Vec3<T>(
            At(o, new(q.X + half, q.Y, q.Z), samples) - At(o, new(q.X - half, q.Y, q.Z), samples),
            At(o, new(q.X, q.Y + half, q.Z), samples) - At(o, new(q.X, q.Y - half, q.Z), samples),
            At(o, new(q.X, q.Y, q.Z + half), samples) - At(o, new(q.X, q.Y, q.Z - half), samples));
        var length = TReal.Sqrt(Vec3<T>.Dot(n, n));
        return length > TReal.From(1e-6) && length < Far ? (d, n * (T.One / length)) : (Far, new(T.Zero, T.Zero, T.One));
    }

    private static T At(Obstacle<T> o, Vec3<T> q, ArrayView<T> samples)
    {
        if (q.X < T.Zero || q.Y < T.Zero || q.Z < T.Zero || q.X >= TReal.From(o.X - 1) || q.Y >= TReal.From(o.Y - 1) || q.Z >= TReal.From(o.Z - 1))
            return Far;
        int i = TReal.ToInt(q.X), j = TReal.ToInt(q.Y), k = TReal.ToInt(q.Z);
        T u = q.X - TReal.From(i), v = q.Y - TReal.From(j), w = q.Z - TReal.From(k);
        var sum = T.Zero;
        for (var c = 0; c < 8; c++)
        {
            int a = c & 1, b = c >> 1 & 1, e = c >> 2;
            sum += samples[o.First + ((k + e) * o.Y + j + b) * o.X + i + a] * (a == 0 ? T.One - u : u) * (b == 0 ? T.One - v : v) * (e == 0 ? T.One - w : w);
        }
        return sum;
    }
}

/// <summary>1つの領域の弾性体が触れうる剛体を、カーネルに渡し、受けた力積を剛体へ返す。</summary>
/// <remarks>力積の合計は固定小数点の整数で行う。加える順序によらず同じ値になり、結果が再現する。</remarks>
public sealed class ObstacleBuffer<T, TReal> : IDisposable where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
{
    /// <summary>剛体1つに使う合計の数: 力積の3成分と、中心のまわりの角力積の3成分。最後に、摩擦で熱になったエネルギーを1つ置く。</summary>
    public const int Channels = 6;
    public const double FixedPoint = 1L << 34;

    private readonly IObstacles? source;
    private readonly List<int> near = [];
    private readonly ContinuumUnits units;
    private readonly Vector3D origin, extent;
    private readonly Obstacle<T>[] all, values;
    /// <summary>剛体ごとの、前の1ステップに押されて変わった速度と角速度。押された向きが前と逆なら 0 にする。</summary>
    private readonly (Vector3D Velocity, Vector3D Angular, Vector3D Last)[] kicks;
    private readonly long[] read;
    private readonly MemoryBuffer1D<Obstacle<T>, Stride1D.Dense> buffer;
    private readonly MemoryBuffer1D<T, Stride1D.Dense> samples;
    private readonly MemoryBuffer1D<long, Stride1D.Dense> sums;

    /// <param name="origin">領域の原点の、ワールド座標。</param>
    /// <param name="extent">領域の大きさ [m]。</param>
    public ObstacleBuffer(Accelerator accelerator, ContinuumUnits units, IObstacles? source, Vector3D origin, Vector3D extent)
    {
        (this.source, this.units, this.origin, this.extent) = (source, units, origin, extent);
        var count = source?.Forms.Count ?? 0;
        Contacts = [.. source?.Forms.Select(f => f.Contact) ?? []];
        var distances = new List<T>();
        kicks = new (Vector3D, Vector3D, Vector3D)[count];
        (all, values) = (new Obstacle<T>[count], new Obstacle<T>[Math.Max(1, count)]);
        for (var i = 0; i < count; i++)
        {
            var form = source!.Forms[i];
            ref var o = ref all[i];
            (o.Kind, o.Id, o.Size, o.Friction) = ((int)form.Kind, i, Vector(form.Size * (1 / units.Length)), TReal.From(form.Contact.Friction));
            if (form.Samples is not { } s)
                continue;
            (o.First, o.X, o.Y, o.Z, o.Low, o.Density) = (distances.Count, s.X, s.Y, s.Z, Vector(s.Low * (1 / units.Length)), TReal.From(units.Length / s.Spacing));
            distances.AddRange(s.Values.Select(v => TReal.From(v / units.Length)));
        }
        buffer = accelerator.Allocate1D(values);
        samples = accelerator.Allocate1D(distances.Count > 0 ? [.. distances] : new T[1]);
        read = new long[count * Channels + 1];
        sums = accelerator.Allocate1D(read);
    }

    /// <summary>剛体ごとの、接触の性質。<see cref="Obstacle{T}.Id"/> の順。</summary>
    public IReadOnlyList<ContactRule> Contacts { get; }
    /// <summary>剛体があるか。</summary>
    public bool Any => all.Length > 0;
    /// <summary>物体が領域の外へ動く解き方では、すべての剛体を渡す。</summary>
    public bool Unbounded { get; init; }
    /// <summary>今、領域に届いている剛体の数。</summary>
    public int Count => near.Count;
    public ArrayView<Obstacle<T>> View => buffer.View;
    public ArrayView<T> Samples => samples.View;
    public ArrayView<long> Sums => sums.View;
    /// <summary>摩擦で熱になったエネルギー [J]。</summary>
    public double Heat { get; private set; }

    /// <summary>領域に届いている剛体の、今の位置と、これからの1ステップの真ん中での速度を渡す。</summary>
    /// <remarks>
    /// 剛体のエネルギーは「力積 × ステップの前後の平均の速度」だけ変わる。弾性体が受け取る仕事を同じ速度で計算しないと、
    /// その差だけエネルギーが増える。真ん中の速度は、前のステップの変わり方が続くとみなして求める。
    /// </remarks>
    public void Send()
    {
        near.Clear();
        for (var i = 0; i < all.Length; i++)
        {
            if (!source!.Present(i))
            {
                kicks[i] = default;
                continue;
            }
            var state = source.State(i);
            var p = state.Pose.Position - origin;
            var apart = p - new Vector3D(Math.Clamp(p.X, 0, extent.X), Math.Clamp(p.Y, 0, extent.Y), Math.Clamp(p.Z, 0, extent.Z));
            if (!Unbounded && apart.Length > source.Forms[i].Radius + units.Length)
            {
                kicks[i] = default;
                continue;
            }
            ref var o = ref values[near.Count];
            o = all[i];
            near.Add(i);
            o.Center = Vector((state.Pose.Position - origin) * (1 / units.Length));
            o.Velocity = Vector((state.Velocity + kicks[i].Velocity * 0.5) * (1 / units.Speed));
            o.Angular = Vector((state.Angular + kicks[i].Angular * 0.5) * units.Time);
            var (x, y, z) = (state.Pose.Rotation.Rotate(Vector3D.UnitX), state.Pose.Rotation.Rotate(Vector3D.UnitY), state.Pose.Rotation.Rotate(Vector3D.UnitZ));
            o.Axes = new()
            {
                M00 = TReal.From(x.X), M01 = TReal.From(y.X), M02 = TReal.From(z.X),
                M10 = TReal.From(x.Y), M11 = TReal.From(y.Y), M12 = TReal.From(z.Y),
                M20 = TReal.From(x.Z), M21 = TReal.From(y.Z), M22 = TReal.From(z.Z),
            };
        }
        if (near.Count > 0)
            buffer.CopyFromCPU(values);
    }

    /// <summary>前に呼んでから受けた力積を、剛体に加える。</summary>
    public void React()
    {
        sums.CopyToCPU(read);
        sums.MemSetToZero();
        var momentum = units.Mass * units.Speed / FixedPoint;
        Heat += read[near.Count * Channels] * (momentum * units.Speed);
        for (var i = 0; i < near.Count; i++)
        {
            Vector3D At(int k) => new(read[i * Channels + k], read[i * Channels + k + 1], read[i * Channels + k + 2]);
            var (impulse, turn) = (At(0) * momentum, At(3) * (momentum * units.Length));
            ref var kick = ref kicks[near[i]];
            if (impulse == Vector3D.Zero && turn == Vector3D.Zero)
            {
                kick = default;
                continue;
            }
            var before = source!.State(near[i]);
            source.Push(near[i], impulse, before.Pose.Position, turn);
            var after = source.State(near[i]);
            // 押される向きが1ステップごとに入れ替わる時は、変わり方が続くとみなせない。
            var steady = Vector3D.Dot(impulse, kick.Last) > 0;
            kick = (steady ? after.Velocity - before.Velocity : default, steady ? after.Angular - before.Angular : default, impulse);
        }
    }

    /// <summary>剛体 obstacle が点 at で受けた力積 impulse と、摩擦で熱になった量を加える。</summary>
    public static void Add(ArrayView<long> sums, int obstacle, Vec3<T> arm, Vec3<T> impulse)
    {
        var turn = Vec3<T>.Cross(arm, impulse);
        var first = obstacle * Channels;
        Atomic.Add(ref sums[first], Fixed(impulse.X));
        Atomic.Add(ref sums[first + 1], Fixed(impulse.Y));
        Atomic.Add(ref sums[first + 2], Fixed(impulse.Z));
        Atomic.Add(ref sums[first + 3], Fixed(turn.X));
        Atomic.Add(ref sums[first + 4], Fixed(turn.Y));
        Atomic.Add(ref sums[first + 5], Fixed(turn.Z));
    }

    public static void AddHeat(ArrayView<long> sums, int count, T heat) => Atomic.Add(ref sums[count * Channels], Fixed(heat));

    private static long Fixed(T value) => TReal.ToLong(value * TReal.From(FixedPoint));
    private static Vec3<T> Vector(Vector3D v) => new(TReal.From(v.X), TReal.From(v.Y), TReal.From(v.Z));

    public void Dispose()
    {
        buffer.Dispose();
        samples.Dispose();
        sums.Dispose();
    }
}
