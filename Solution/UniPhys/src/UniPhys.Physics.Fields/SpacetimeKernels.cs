using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Runtime.Intrinsics;
using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;

namespace UniPhys.Physics.Fields;

/// <summary>カーネルで使う実数。GPU では1つずつ、CPU では8個ずつ、同じ式で計算する。</summary>
internal interface ILane<V> where V : struct, ILane<V>
{
    static abstract V operator +(V a, V b);
    static abstract V operator -(V a, V b);
    static abstract V operator *(V a, V b);
    static abstract V operator /(V a, V b);
    static abstract V operator +(V a, float b);
    static abstract V operator *(V a, float b);
    static abstract V Of(float value);
    static abstract V Sqrt(V value);
    /// <summary>v が 0 以上なら a、負なら b。</summary>
    static abstract V Choose(V v, V a, V b);
    /// <summary>すべて負か。</summary>
    static abstract bool Below(V v);
}

/// <summary>番号の場所から、実数を読み書きする元。</summary>
internal interface ISource<V> where V : struct, ILane<V>
{
    V At(int index);
    void Put(int index, V value);
}

internal readonly struct One(float value) : ILane<One>
{
    public readonly float Value = value;

    public static One operator +(One a, One b) => new(a.Value + b.Value);
    public static One operator -(One a, One b) => new(a.Value - b.Value);
    public static One operator *(One a, One b) => new(a.Value * b.Value);
    public static One operator /(One a, One b) => new(a.Value / b.Value);
    public static One operator +(One a, float b) => new(a.Value + b);
    public static One operator *(One a, float b) => new(a.Value * b);
    public static One Of(float value) => new(value);
    public static One Sqrt(One value) => new(XMath.Sqrt(value.Value));
    public static One Choose(One v, One a, One b) => v.Value >= 0f ? a : b;
    public static bool Below(One v) => v.Value < 0f;
}

internal readonly struct ViewSource(ArrayView<float> view) : ISource<One>
{
    private readonly ArrayView<float> view = view;

    public One At(int index) => new(view[index]);
    public void Put(int index, One value) => view[index] = value.Value;
}

internal readonly struct Eight(Vector256<float> value) : ILane<Eight>
{
    public readonly Vector256<float> Value = value;

    public static Eight operator +(Eight a, Eight b) => new(a.Value + b.Value);
    public static Eight operator -(Eight a, Eight b) => new(a.Value - b.Value);
    public static Eight operator *(Eight a, Eight b) => new(a.Value * b.Value);
    public static Eight operator /(Eight a, Eight b) => new(a.Value / b.Value);
    public static Eight operator +(Eight a, float b) => new(a.Value + Vector256.Create(b));
    public static Eight operator *(Eight a, float b) => new(a.Value * Vector256.Create(b));
    public static Eight Of(float value) => new(Vector256.Create(value));
    public static Eight Sqrt(Eight value) => new(Vector256.Sqrt(value.Value));
    public static Eight Choose(Eight v, Eight a, Eight b) => new(Vector256.ConditionalSelect(Vector256.GreaterThanOrEqual(v.Value, Vector256<float>.Zero), a.Value, b.Value));
    public static bool Below(Eight v) => Vector256.LessThanAll(v.Value, Vector256<float>.Zero);
}

/// <summary>固定した配列の、続いた8個を読む。範囲は、呼ぶ側が保証する。</summary>
internal readonly unsafe struct ArraySource(float* array) : ISource<Eight>
{
    private readonly float* array = array;

    /// <summary>array は、GC.AllocateArray で固定して作った配列。</summary>
    public static ArraySource Of(float[] array) => new((float*)Marshal.UnsafeAddrOfPinnedArrayElement(array, 0));

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public Eight At(int index) => new(Vector256.Load(array + index));
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void Put(int index, Eight value) => value.Value.Store(array + index);
}

/// <summary>配列を1つずつ読む。</summary>
internal readonly struct ArrayOne(float[] array) : ISource<One>
{
    private readonly float[] array = array;

    public One At(int index) => new(array[index]);
    public void Put(int index, One value) => array[index] = value.Value;
}

/// <summary>対称な3×3の行列。</summary>
internal struct Sym<V>(V xx, V xy, V xz, V yy, V yz, V zz) where V : struct, ILane<V>
{
    public V XX = xx, XY = xy, XZ = xz, YY = yy, YZ = yz, ZZ = zz;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Sym<V> operator +(in Sym<V> a, in Sym<V> b) => new(a.XX + b.XX, a.XY + b.XY, a.XZ + b.XZ, a.YY + b.YY, a.YZ + b.YZ, a.ZZ + b.ZZ);
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Sym<V> operator -(in Sym<V> a, in Sym<V> b) => new(a.XX - b.XX, a.XY - b.XY, a.XZ - b.XZ, a.YY - b.YY, a.YZ - b.YZ, a.ZZ - b.ZZ);
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Sym<V> operator *(in Sym<V> a, V s) => new(a.XX * s, a.XY * s, a.XZ * s, a.YY * s, a.YZ * s, a.ZZ * s);
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Sym<V> operator *(in Sym<V> a, float s) => new(a.XX * s, a.XY * s, a.XZ * s, a.YY * s, a.YZ * s, a.ZZ * s);

    /// <summary>行列 × ベクトル。</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Triple<V> operator *(in Sym<V> a, in Triple<V> v) => new(a.XX * v.X + a.XY * v.Y + a.XZ * v.Z, a.XY * v.X + a.YY * v.Y + a.YZ * v.Z, a.XZ * v.X + a.YZ * v.Y + a.ZZ * v.Z);

    /// <summary>全部の成分どうしの積の和。</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static V Sum(in Sym<V> a, in Sym<V> b) => a.XX * b.XX + a.YY * b.YY + a.ZZ * b.ZZ + (a.XY * b.XY + a.XZ * b.XZ + a.YZ * b.YZ) * 2f;

    /// <summary>v wᵀ + w vᵀ の半分。</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Sym<V> Outer(in Triple<V> v, in Triple<V> w) => new(v.X * w.X, (v.X * w.Y + v.Y * w.X) * 0.5f, (v.X * w.Z + v.Z * w.X) * 0.5f, v.Y * w.Y, (v.Y * w.Z + v.Z * w.Y) * 0.5f, v.Z * w.Z);

    /// <summary>単位行列を足す。</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public Sym<V> Raised() => new(XX + 1f, XY, XZ, YY + 1f, YZ, ZZ + 1f);

    /// <summary>行列式が 1 の時の逆行列。</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public Sym<V> Inverse() => new(YY * ZZ - YZ * YZ, XZ * YZ - XY * ZZ, XY * YZ - XZ * YY, XX * ZZ - XZ * XZ, XY * XZ - XX * YZ, XX * YY - XY * XY);

    public Triple<V> Row0 => new(XX, XY, XZ);
    public Triple<V> Row1 => new(XY, YY, YZ);
    public Triple<V> Row2 => new(XZ, YZ, ZZ);
}

internal struct Triple<V>(V x, V y, V z) where V : struct, ILane<V>
{
    public V X = x, Y = y, Z = z;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Triple<V> operator +(in Triple<V> a, in Triple<V> b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Triple<V> operator -(in Triple<V> a, in Triple<V> b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Triple<V> operator *(in Triple<V> a, V s) => new(a.X * s, a.Y * s, a.Z * s);
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Triple<V> operator *(in Triple<V> a, float s) => new(a.X * s, a.Y * s, a.Z * s);
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static V Dot(in Triple<V> a, in Triple<V> b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
}

/// <summary>x、y、z の向きについての3つの対称な行列。</summary>
internal struct Triad<V>(in Sym<V> x, in Sym<V> y, in Sym<V> z) where V : struct, ILane<V>
{
    public Sym<V> X = x, Y = y, Z = z;

    /// <summary>v の成分で重みを付けた和。</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Sym<V> Mix(in Triad<V> t, in Triple<V> v) => t.X * v.X + t.Y * v.Y + t.Z * v.Z;

    /// <summary>それぞれの行列と m の、全部の成分どうしの積の和。</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Triple<V> Sums(in Triad<V> t, in Sym<V> m) => new(Sym<V>.Sum(t.X, m), Sym<V>.Sum(t.Y, m), Sym<V>.Sum(t.Z, m));
}

/// <summary>ある点の、量の値と、位置による微分。</summary>
internal interface IJet<V> where V : struct, ILane<V>
{
    V Value(int part);
    Triple<V> First(int part);
    Sym<V> Second(int part);
}

/// <summary>格子の1点のまわりの値と、その差分。</summary>
/// <param name="ax">x の向きの、番号の微分 dξ/dx。bx は d²ξ/dx²。</param>
internal readonly struct Near<V, S>(S u, SpacetimeShape s, int at, V ax, V ay, V az, V bx, V by, V bz) : IJet<V> where V : struct, ILane<V> where S : struct, ISource<V>
{
    private readonly S u = u;
    private readonly int apart = s.Part, row = s.Row, plane = s.Plane, at = at;
    private readonly V ax = ax, ay = ay, az = az, bx = bx, by = by, bz = bz;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public V Value(int part) => u.At(apart * part + at);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static V Slope(S u, int c, int s) => (u.At(c + s) - u.At(c - s)) * (2f / 3f) - (u.At(c + 2 * s) - u.At(c - 2 * s)) * (1f / 12f);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public Triple<V> First(int part)
    {
        var c = apart * part + at;
        return new(ax * Slope(u, c, 1), ay * Slope(u, c, row), az * Slope(u, c, plane));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static V Curve(S u, int c, int s)
    {
        var v = u.At(c);
        return (u.At(c + s) - v + (u.At(c - s) - v)) * (4f / 3f) - (u.At(c + 2 * s) - v + (u.At(c - 2 * s) - v)) * (1f / 12f);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static V Cross(S u, int c, int s, int t) => (Slope(u, c + t, s) - Slope(u, c - t, s)) * (2f / 3f) - (Slope(u, c + 2 * t, s) - Slope(u, c - 2 * t, s)) * (1f / 12f);

    public Sym<V> Second(int part)
    {
        var c = apart * part + at;
        var first = First(part);
        return new(
            ax * ax * Curve(u, c, 1) + bx / ax * first.X, ax * ay * Cross(u, c, 1, row), ax * az * Cross(u, c, 1, plane),
            ay * ay * Curve(u, c, row) + by / ay * first.Y, ay * az * Cross(u, c, row, plane), az * az * Curve(u, c, plane) + bz / az * first.Z);
    }

    /// <summary>流れ v に乗って運ばれる分 v·∂ と、格子の幅ほどの細かい波を消す項（Kreiss–Oliger、6次）の和。</summary>
    public V Carried(int part, Triple<V> v, float smoothing)
    {
        var c = apart * part + at;
        return Along(u, c, 1, ax, v.X, smoothing) + Along(u, c, row, ay, v.Y, smoothing) + Along(u, c, plane, az, v.Z, smoothing);
    }

    /// <summary>1つの向きの分。運ばれる分は、流れの来る側を重く見る4次の差分。</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static V Along(S u, int c, int s, V a, V v, float smoothing)
    {
        var o = u.At(c);
        V p1 = u.At(c + s) - o, p2 = u.At(c + 2 * s) - o, p3 = u.At(c + 3 * s) - o, m1 = u.At(c - s) - o, m2 = u.At(c - 2 * s) - o, m3 = u.At(c - 3 * s) - o;
        var ahead = p1 * 1.5f - m1 * 0.25f - p2 * 0.5f + p3 * (1f / 12f);
        var behind = m1 * -1.5f + p1 * 0.25f + m2 * 0.5f - m3 * (1f / 12f);
        return a * (v * V.Choose(v, ahead, behind) + (p3 + m3 - (p2 + m2) * 6f + (p1 + m1) * 15f) * (smoothing / 64f));
    }
}

/// <summary>x の向きの1行について、先にまとめて求めた微分。CPU で、差分と式を分けて速く計算するために使う。</summary>
/// <param name="row">Slots 個の行の並び。1行は wide 個。</param>
internal readonly struct RowJet<V, S>(S u, S row, int apart, int at, int i, int wide) : IJet<V> where V : struct, ILane<V> where S : struct, ISource<V>
{
    /// <summary>1回の微分 3 × 22、2回の微分 6 × 11、運ばれる分 22。</summary>
    public const int Slots = 3 * SpacetimeSolver.Parts + 6 * 11 + SpacetimeSolver.Parts, Seconds = 3 * SpacetimeSolver.Parts, Carries = Seconds + 6 * 11;

    private readonly S u = u, row = row;
    private readonly int apart = apart, at = at, i = i, wide = wide;

    /// <summary>2回の微分を使う量（χ、γ̃、α、β）の中の順番。</summary>
    public static int Order(int part) => part < SpacetimeSolver.Bend ? part : part - SpacetimeSolver.Lapse + SpacetimeSolver.Bend;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private V Slot(int slot) => row.At(slot * wide + i);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public V Value(int part) => u.At(apart * part + at);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public Triple<V> First(int part) => new(Slot(3 * part), Slot(3 * part + 1), Slot(3 * part + 2));

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public Sym<V> Second(int part)
    {
        var slot = Seconds + 6 * Order(part);
        return new(Slot(slot), Slot(slot + 1), Slot(slot + 2), Slot(slot + 3), Slot(slot + 4), Slot(slot + 5));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public V Carried(int part) => Slot(Carries + part);
}

/// <summary>時空の変化の式（Z4c）。</summary>
internal static class SpacetimeRate<V> where V : struct, ILane<V>
{
    private const float third = 1f / 3f;

    /// <summary>6つの成分の、1回の微分。x、y、z の向きの順。</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Triad<V> Slopes(in Triple<V> xx, in Triple<V> xy, in Triple<V> xz, in Triple<V> yy, in Triple<V> yz, in Triple<V> zz) => new(
        new(xx.X, xy.X, xz.X, yy.X, yz.X, zz.X), new(xx.Y, xy.Y, xz.Y, yy.Y, yz.Y, zz.Y), new(xx.Z, xy.Z, xz.Z, yy.Z, yz.Z, zz.Z));

    /// <summary>下付きの接続 Γ_{kij} = (∂i g_{kj} + ∂j g_{ki} − ∂k g_{ij})/2。X、Y、Z が k。</summary>
    private static Triad<V> Lower(in Triad<V> d) => new(
        new(d.X.XX * 0.5f, d.Y.XX * 0.5f, d.Z.XX * 0.5f, d.Y.XY - d.X.YY * 0.5f, (d.Y.XZ + d.Z.XY - d.X.YZ) * 0.5f, d.Z.XZ - d.X.ZZ * 0.5f),
        new(d.X.XY - d.Y.XX * 0.5f, d.X.YY * 0.5f, (d.X.YZ + d.Z.XY - d.Y.XZ) * 0.5f, d.Y.YY * 0.5f, d.Z.YY * 0.5f, d.Z.YZ - d.Y.ZZ * 0.5f),
        new(d.X.XZ - d.Z.XX * 0.5f, (d.X.YZ + d.Y.XZ - d.Z.XY) * 0.5f, d.X.ZZ * 0.5f, d.Y.YZ - d.Z.YY * 0.5f, d.Y.ZZ * 0.5f, d.Z.ZZ * 0.5f));

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Triple<V> Vector<J>(in J u, int part) where J : struct, IJet<V> => new(u.Value(part), u.Value(part + 1), u.Value(part + 2));

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Sym<V> Matrix<J>(in J u, int part) where J : struct, IJet<V> => new(u.Value(part), u.Value(part + 1), u.Value(part + 2), u.Value(part + 3), u.Value(part + 4), u.Value(part + 5));

    /// <summary>1つめの添字を逆行列で上げる。</summary>
    private static Triad<V> Raise(in Triad<V> low, in Sym<V> up) => new(Triad<V>.Mix(low, up.Row0), Triad<V>.Mix(low, up.Row1), Triad<V>.Mix(low, up.Row2));

    /// <summary>計量の差分から求めた Γ̃。</summary>
    public static Triple<V> Connect<S>(in Near<V, S> u) where S : struct, ISource<V>
    {
        var up = Matrix(u, SpacetimeSolver.Metric).Raised().Inverse();
        return Triad<V>.Sums(Raise(Lower(Slopes(u.First(1), u.First(2), u.First(3), u.First(4), u.First(5), u.First(6))), up), up);
    }

    /// <summary>Γ(ij)k を、k ごとの対称な行列に並べ替える。</summary>
    private static Triad<V> Turned(in Triad<V> l) => new(
        new(l.X.XX, (l.X.XY + l.Y.XX) * 0.5f, (l.X.XZ + l.Z.XX) * 0.5f, l.Y.XY, (l.Y.XZ + l.Z.XY) * 0.5f, l.Z.XZ),
        new(l.X.XY, (l.X.YY + l.Y.XY) * 0.5f, (l.X.YZ + l.Z.XY) * 0.5f, l.Y.YY, (l.Y.YZ + l.Z.YY) * 0.5f, l.Z.YZ),
        new(l.X.XZ, (l.X.YZ + l.Y.XZ) * 0.5f, (l.X.ZZ + l.Z.XZ) * 0.5f, l.Y.YZ, (l.Y.ZZ + l.Z.YZ) * 0.5f, l.Z.ZZ));

    /// <summary>γ̃^{lm} (2 Γ^k_{l(i} Γ_{j)km} + Γ^k_{im} Γ_{klj}) の、1つの k の分。</summary>
    /// <param name="joint">Γ^k_{ij}。low は Γ_{kij}。</param>
    /// <param name="x">Γ_{xkm} の m の並び。y、z も同じ。</param>
    private static Sym<V> Squares(in Sym<V> joint, in Sym<V> low, in Sym<V> up, in Triple<V> x, in Triple<V> y, in Triple<V> z)
    {
        Triple<V> r0 = up * joint.Row0, r1 = up * joint.Row1, r2 = up * joint.Row2;
        Triple<V> yy = y + low.Row1, zz = z + low.Row2;
        return new(
            Triple<V>.Dot(r0, x * 2f + low.Row0), Triple<V>.Dot(r0, yy) + Triple<V>.Dot(r1, x), Triple<V>.Dot(r0, zz) + Triple<V>.Dot(r2, x),
            Triple<V>.Dot(r1, y + yy), Triple<V>.Dot(r1, zz) + Triple<V>.Dot(r2, y), Triple<V>.Dot(r2, z + zz));
    }

    /// <summary>1つの量ずつの、時間の変化。並びは SpacetimeSolver と同じ。</summary>
    public struct Change
    {
        public V Chi, Bend, Theta, Lapse;
        public Sym<V> Metric, Strain;
        public Triple<V> Gamma, Shift;
    }

    /// <summary>計量と、そこから決まる量。</summary>
    /// <remarks>式は、いくつかの関数に分けてある。1つの関数が長すぎると、CPU の JIT が中の小さな関数を展開しなくなり、数倍遅くなる。</remarks>
    private struct Frame
    {
        public V Chi, Lapse, Over;
        public Sym<V> Metric, Up;
        public Triad<V> Low, Joint;
        /// <summary>計量から求めた Γ̃。</summary>
        public Triple<V> Exact, SlopeChi, SlopeLapse;
        /// <summary>−(2/3) ∂β。</summary>
        public V Spread;
    }

    private static Frame Prepare<J>(in J u) where J : struct, IJet<V>
    {
        Frame f;
        f.Chi = u.Value(SpacetimeSolver.Chi) + 1f;
        f.Lapse = u.Value(SpacetimeSolver.Lapse) + 1f;
        f.Over = V.Of(1f) / f.Chi;
        f.Metric = Matrix(u, SpacetimeSolver.Metric).Raised();
        f.Up = f.Metric.Inverse();
        f.SlopeChi = u.First(SpacetimeSolver.Chi);
        f.SlopeLapse = u.First(SpacetimeSolver.Lapse);
        f.Low = Lower(Slopes(u.First(1), u.First(2), u.First(3), u.First(4), u.First(5), u.First(6)));
        f.Joint = Raise(f.Low, f.Up);
        f.Exact = Triad<V>.Sums(f.Joint, f.Up);
        f.Spread = (u.First(19).X + u.First(20).Y + u.First(21).Z) * (-2f * third);
        return f;
    }

    /// <summary>2回の微分の跡 γ̃^{lm} ∂l ∂m。</summary>
    private static V Trace<J>(in J u, int part, in Sym<V> up) where J : struct, IJet<V> => Sym<V>.Sum(u.Second(part), up);

    /// <summary>体積を除いた計量の曲率 R̃ij の、Squares のほかの部分。</summary>
    private static Sym<V> Curvature<J>(in J u, in Frame f) where J : struct, IJet<V> =>
        new Sym<V>(Trace(u, 1, f.Up), Trace(u, 2, f.Up), Trace(u, 3, f.Up), Trace(u, 4, f.Up), Trace(u, 5, f.Up), Trace(u, 6, f.Up)) * -0.5f
        + Join(f.Metric, u.First(14), u.First(15), u.First(16)) + Triad<V>.Mix(Turned(f.Low), f.Exact);

    /// <summary>m_k(i v^k_j)。x、y、z は v^k の並び。</summary>
    private static Sym<V> Join(in Sym<V> m, in Triple<V> x, in Triple<V> y, in Triple<V> z) => Sym<V>.Outer(m.Row0, x) + Sym<V>.Outer(m.Row1, y) + Sym<V>.Outer(m.Row2, z);

    private static Sym<V> Squares(in Frame f) =>
        Squares(f.Joint.X, f.Low.X, f.Up, f.Low.X.Row0, f.Low.Y.Row0, f.Low.Z.Row0)
        + Squares(f.Joint.Y, f.Low.Y, f.Up, f.Low.X.Row1, f.Low.Y.Row1, f.Low.Z.Row1)
        + Squares(f.Joint.Z, f.Low.Z, f.Up, f.Low.X.Row2, f.Low.Y.Row2, f.Low.Z.Row2);

    /// <summary>χ による曲率。</summary>
    private static Sym<V> Swelling<J>(in J u, in Frame f) where J : struct, IJet<V>
    {
        var second = u.Second(SpacetimeSolver.Chi) - Triad<V>.Mix(f.Joint, f.SlopeChi);
        return (second + f.Metric * Sym<V>.Sum(second, f.Up)) * (f.Over * 0.5f)
            - (Sym<V>.Outer(f.SlopeChi, f.SlopeChi) + f.Metric * (Triple<V>.Dot(f.SlopeChi, f.Up * f.SlopeChi) * 3f)) * (f.Over * f.Over * 0.25f);
    }

    /// <summary>時計の進みの2回の共変微分。</summary>
    private static Sym<V> Pull<J>(in J u, in Frame f) where J : struct, IJet<V> =>
        u.Second(SpacetimeSolver.Lapse) - Triad<V>.Mix(f.Joint, f.SlopeLapse)
        + (Sym<V>.Outer(f.SlopeLapse, f.SlopeChi) * 2f - f.Metric * Triple<V>.Dot(f.Up * f.SlopeChi, f.SlopeLapse)) * (f.Over * 0.5f);

    /// <summary>座標の流れによる、対称な行列の変化 2 m_k(i ∂j)β^k − (2/3) m ∂β。</summary>
    private static Sym<V> Drag<J>(in J u, in Sym<V> m, V spread) where J : struct, IJet<V> =>
        Join(m, u.First(19), u.First(20), u.First(21)) * 2f + m * spread;

    /// <summary>座標の流れによる Γ̃ の変化。</summary>
    private static Triple<V> Flow<J>(in J u, in Frame f) where J : struct, IJet<V>
    {
        Sym<V> x = u.Second(19), y = u.Second(20), z = u.Second(21);
        return new Triple<V>(Sym<V>.Sum(x, f.Up), Sym<V>.Sum(y, f.Up), Sym<V>.Sum(z, f.Up)) + f.Up * new Triple<V>(x.XX + y.XY + z.XZ, x.XY + y.YY + z.YZ, x.XZ + y.YZ + z.ZZ) * third
            - new Triple<V>(Triple<V>.Dot(f.Exact, u.First(19)), Triple<V>.Dot(f.Exact, u.First(20)), Triple<V>.Dot(f.Exact, u.First(21))) - f.Exact * f.Spread;
    }

    /// <summary>曲率による Γ̃ の変化。strain は、添字を2つ上げた Ã。</summary>
    private static Triple<V> Push<J>(in J u, in Frame f, in Sym<V> strain, float damping) where J : struct, IJet<V>
    {
        var twice = f.Lapse * 2f;
        return strain * (f.SlopeLapse * -2f - f.SlopeChi * (f.Lapse * f.Over * 3f)) + Triad<V>.Sums(f.Joint, strain) * twice
            - f.Up * (u.First(SpacetimeSolver.Bend) * 2f + u.First(SpacetimeSolver.Theta)) * (twice * third)
            - (Vector(u, SpacetimeSolver.Gamma) - f.Exact) * (twice * damping);
    }

    /// <summary>添字を2つ上げたもの。x、y、z は、1つ上げたものの行。</summary>
    private static Sym<V> Lift(in Sym<V> up, in Triple<V> x, in Triple<V> y, in Triple<V> z) => new(
        Triple<V>.Dot(x, up.Row0), Triple<V>.Dot(x, up.Row1), Triple<V>.Dot(x, up.Row2), Triple<V>.Dot(y, up.Row1), Triple<V>.Dot(y, up.Row2), Triple<V>.Dot(z, up.Row2));

    /// <summary>曲率 ricci と、時計の進みの差 pull による Ã の変化。</summary>
    private static Sym<V> Strain(in Frame f, in Sym<V> ricci, in Sym<V> pull, in Sym<V> a, in Sym<V> twice, V whole)
    {
        var push = ricci * f.Lapse - pull;
        return (push - f.Metric * (Sym<V>.Sum(push, f.Up) * third)) * f.Chi + (a * whole - twice * 2f) * f.Lapse;
    }

    public static Change Of<J>(in J u, SpacetimeShape s) where J : struct, IJet<V>
    {
        var f = Prepare(u);
        var ricci = Curvature(u, f);
        ricci += Squares(f);
        ricci += Swelling(u, f);
        var pull = Pull(u, f);
        var a = Matrix(u, SpacetimeSolver.Strain);
        Triple<V> ax = a * f.Up.Row0, ay = a * f.Up.Row1, az = a * f.Up.Row2;
        var up = Lift(f.Up, ax, ay, az);

        Change d;
        d.Metric = Drag(u, f.Metric, f.Spread) - a * (f.Lapse * 2f);
        d.Gamma = Flow(u, f);
        d.Gamma += Push(u, f, up, s.Damping);
        V bend = u.Value(SpacetimeSolver.Bend), theta = u.Value(SpacetimeSolver.Theta);
        V whole = bend + theta * 2f, square = Sym<V>.Sum(a, up);
        d.Strain = Strain(f, ricci, pull, a, Join(a, ax, ay, az), whole);
        d.Strain += Drag(u, a, f.Spread);
        d.Chi = f.Chi * (f.Lapse * whole * (2f * third) + f.Spread);
        d.Bend = f.Lapse * (square + whole * whole * third + theta * s.Damping) - f.Chi * Sym<V>.Sum(pull, f.Up);
        d.Theta = f.Lapse * ((f.Chi * Sym<V>.Sum(ricci, f.Up) - square + whole * whole * (2f * third)) * 0.5f - theta * (2f * s.Damping));
        d.Lapse = f.Lapse * bend * -2f;
        d.Shift = Vector(u, SpacetimeSolver.Gamma) * 0.75f - Vector(u, SpacetimeSolver.Shift) * s.Slowing;
        return d;
    }

    /// <summary>外へ出ていく重力波の強さ Ψ4。X が実部、Y が虚部。遠くでは、波によるゆがみの2回の時間微分（−ḧ₊ と ḧ×）になる。</summary>
    /// <remarks>真空の Weyl 曲率を、電気的な部分 E = R + K K − K² と、磁気的な部分 B = curl K に分け、p から決めた3つの向きの成分を組み合わせる。</remarks>
    /// <param name="p">座標の中心から見た位置。z 軸の上には置けない。</param>
    public static Triple<V> Wave<J>(in J u, in Triple<V> p) where J : struct, IJet<V>
    {
        var f = Prepare(u);
        var ricci = Curvature(u, f) + Squares(f) + Swelling(u, f);
        var whole = u.Value(SpacetimeSolver.Bend) + u.Value(SpacetimeSolver.Theta) * 2f;
        var bend = (Matrix(u, SpacetimeSolver.Strain) + f.Metric * (whole * third)) * f.Over;

        // 長さ 1 で互いに直角な3つの向き。r は外向き、t は緯度、a は経度の向き。
        V none = V.Of(0f);
        var a = Unit(f, new(p.Y * -1f, p.X, none));
        var r = Straight(f, p, a);
        r = Unit(f, r);
        var t = Straight(f, Straight(f, new(p.X * p.Z, p.Y * p.Z, (p.X * p.X + p.Y * p.Y) * -1f), a), r);
        t = Unit(f, t);

        // E。K の2乗は、向きに掛けたものどうしの内積。
        Triple<V> kt = bend * t, ka = bend * a;
        var inner = f.Up * f.Chi;
        V tt = Form(ricci, t, t) + whole * Form(bend, t, t) - Triple<V>.Dot(kt, inner * kt);
        V aa = Form(ricci, a, a) + whole * Form(bend, a, a) - Triple<V>.Dot(ka, inner * ka);
        V ta = Form(ricci, t, a) + whole * Form(bend, t, a) - Triple<V>.Dot(kt, inner * ka);
        // B は、K の微分の反対称な組み合わせ。
        V bta = (Turn(u, f, bend, a, r, a) + Turn(u, f, bend, r, t, t)) * 0.5f;
        V btt = Turn(u, f, bend, a, r, t), baa = Turn(u, f, bend, r, t, a);
        return new((tt - aa) * 0.5f - bta, (btt - baa) * -0.5f - ta, none);
    }

    private static V Form(in Sym<V> m, in Triple<V> v, in Triple<V> w) => Triple<V>.Dot(v, m * w);

    private static Triple<V> Unit(in Frame f, in Triple<V> v) => v * V.Sqrt(f.Chi / Form(f.Metric, v, v));

    /// <summary>v から、長さ 1 の w の向きの成分を除く。</summary>
    private static Triple<V> Straight(in Frame f, in Triple<V> v, in Triple<V> w) => v - w * (Form(f.Metric, v, w) * f.Over);

    /// <summary>(D_v K)(w, z) − (D_w K)(v, z)。</summary>
    private static V Turn<J>(in J u, in Frame f, in Sym<V> bend, in Triple<V> v, in Triple<V> w, in Triple<V> z) where J : struct, IJet<V> =>
        Form(Along(u, f, bend, v), w, z) - Form(Along(u, f, bend, w), v, z) - Triple<V>.Dot(Joined(f, v, z), bend * w) + Triple<V>.Dot(Joined(f, w, z), bend * v);

    /// <summary>接続の項を除いた、v の向きの K の微分。</summary>
    private static Sym<V> Along<J>(in J u, in Frame f, in Sym<V> bend, in Triple<V> v) where J : struct, IJet<V>
    {
        var whole = u.Value(SpacetimeSolver.Bend) + u.Value(SpacetimeSolver.Theta) * 2f;
        var slope = Triple<V>.Dot(u.First(SpacetimeSolver.Bend) + u.First(SpacetimeSolver.Theta) * 2f, v);
        return (Slope(u, SpacetimeSolver.Strain, v) + Slope(u, SpacetimeSolver.Metric, v) * (whole * third) + f.Metric * (slope * third)) * f.Over - bend * (Triple<V>.Dot(f.SlopeChi, v) * f.Over);
    }

    private static Sym<V> Slope<J>(in J u, int part, in Triple<V> v) where J : struct, IJet<V> => new(
        Triple<V>.Dot(u.First(part), v), Triple<V>.Dot(u.First(part + 1), v), Triple<V>.Dot(u.First(part + 2), v),
        Triple<V>.Dot(u.First(part + 3), v), Triple<V>.Dot(u.First(part + 4), v), Triple<V>.Dot(u.First(part + 5), v));

    /// <summary>空間の計量の接続 Γ^m_{kj} v^k z^j。</summary>
    private static Triple<V> Joined(in Frame f, in Triple<V> v, in Triple<V> z) =>
        new Triple<V>(Form(f.Joint.X, v, z), Form(f.Joint.Y, v, z), Form(f.Joint.Z, v, z))
        - (v * Triple<V>.Dot(f.SlopeChi, z) + z * Triple<V>.Dot(f.SlopeChi, v) - f.Up * f.SlopeChi * Form(f.Metric, v, z)) * (f.Over * 0.5f);
}

/// <summary>1つの段の計算。stage での時間の変化を求め、sum に重みを付けて足し、次の段の値を next に書く。</summary>
/// <param name="axis">向きごとの、位置、番号の微分 dξ/dx、d²ξ/dx²。</param>
internal readonly struct SpacetimeStage<V, S>(SpacetimeShape shape, float weight, float reach, S axis, S now, S stage, S sum, S next) where V : struct, ILane<V> where S : struct, ISource<V>
{
    private readonly SpacetimeShape shape = shape;
    private readonly float weight = weight, reach = reach;
    private readonly S axis = axis, now = now, stage = stage, sum = sum, next = next;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void Put(int part, V rate, int at, V fresh)
    {
        var c = part * shape.Part + at;
        var before = sum.At(c);
        sum.Put(c, V.Choose(fresh, before + rate * weight, before));
        next.Put(c, now.At(c) + rate * reach);
    }

    /// <summary>内側の点。</summary>
    public void Inner(int i, int j, int k)
    {
        var (n, at) = (shape.Line, shape.At(i, j, k));
        var near = new Near<V, S>(stage, shape, at, axis.At(n + i), axis.At(4 * n + j), axis.At(7 * n + k), axis.At(2 * n + i), axis.At(5 * n + j), axis.At(8 * n + k));
        var d = SpacetimeRate<V>.Of(near, shape);
        if (shape.Slots > SpacetimeSolver.Parts)
        {
            d = GasRate<V>.Weigh(d, near, shape.Index);
            Flow(i, j, k, axis.At(4 * n + j), axis.At(7 * n + k), V.Of(0f));
        }
        var shift = SpacetimeRate<V>.Vector(near, SpacetimeSolver.Shift);
        var fresh = V.Of(0f);
        Put(0, d.Chi + near.Carried(0, shift, shape.Smoothing), at, fresh);
        Put(1, d.Metric.XX + near.Carried(1, shift, shape.Smoothing), at, fresh);
        Put(2, d.Metric.XY + near.Carried(2, shift, shape.Smoothing), at, fresh);
        Put(3, d.Metric.XZ + near.Carried(3, shift, shape.Smoothing), at, fresh);
        Put(4, d.Metric.YY + near.Carried(4, shift, shape.Smoothing), at, fresh);
        Put(5, d.Metric.YZ + near.Carried(5, shift, shape.Smoothing), at, fresh);
        Put(6, d.Metric.ZZ + near.Carried(6, shift, shape.Smoothing), at, fresh);
        Put(7, d.Bend + near.Carried(7, shift, shape.Smoothing), at, fresh);
        Put(8, d.Strain.XX + near.Carried(8, shift, shape.Smoothing), at, fresh);
        Put(9, d.Strain.XY + near.Carried(9, shift, shape.Smoothing), at, fresh);
        Put(10, d.Strain.XZ + near.Carried(10, shift, shape.Smoothing), at, fresh);
        Put(11, d.Strain.YY + near.Carried(11, shift, shape.Smoothing), at, fresh);
        Put(12, d.Strain.YZ + near.Carried(12, shift, shape.Smoothing), at, fresh);
        Put(13, d.Strain.ZZ + near.Carried(13, shift, shape.Smoothing), at, fresh);
        Put(14, d.Gamma.X + near.Carried(14, shift, shape.Smoothing), at, fresh);
        Put(15, d.Gamma.Y + near.Carried(15, shift, shape.Smoothing), at, fresh);
        Put(16, d.Gamma.Z + near.Carried(16, shift, shape.Smoothing), at, fresh);
        Put(17, d.Theta + near.Carried(17, shift, shape.Smoothing), at, fresh);
        Put(18, d.Lapse + near.Carried(18, shift, shape.Smoothing), at, fresh);
        Put(19, d.Shift.X + near.Carried(19, shift, shape.Smoothing), at, fresh);
        Put(20, d.Shift.Y + near.Carried(20, shift, shape.Smoothing), at, fresh);
        Put(21, d.Shift.Z + near.Carried(21, shift, shape.Smoothing), at, fresh);
    }

    /// <summary>内側の、続いた点。微分は row に求めてある。</summary>
    /// <param name="ay">y の向きの番号の微分。az も同じ。</param>
    /// <param name="fresh">負の所は、sum に足さない（もう足してある）。</param>
    public void Inner(int i, int j, int k, S row, V ay, V az, V fresh)
    {
        var (n, at) = (shape.Line, shape.At(i, j, k));
        var jet = new RowJet<V, S>(stage, row, shape.Part, at, i, n);
        var d = SpacetimeRate<V>.Of(jet, shape);
        if (shape.Slots > SpacetimeSolver.Parts)
        {
            d = GasRate<V>.Weigh(d, jet, shape.Index);
            Flow(i, j, k, ay, az, fresh);
        }
        Put(0, d.Chi + jet.Carried(0), at, fresh);
        Put(1, d.Metric.XX + jet.Carried(1), at, fresh);
        Put(2, d.Metric.XY + jet.Carried(2), at, fresh);
        Put(3, d.Metric.XZ + jet.Carried(3), at, fresh);
        Put(4, d.Metric.YY + jet.Carried(4), at, fresh);
        Put(5, d.Metric.YZ + jet.Carried(5), at, fresh);
        Put(6, d.Metric.ZZ + jet.Carried(6), at, fresh);
        Put(7, d.Bend + jet.Carried(7), at, fresh);
        Put(8, d.Strain.XX + jet.Carried(8), at, fresh);
        Put(9, d.Strain.XY + jet.Carried(9), at, fresh);
        Put(10, d.Strain.XZ + jet.Carried(10), at, fresh);
        Put(11, d.Strain.YY + jet.Carried(11), at, fresh);
        Put(12, d.Strain.YZ + jet.Carried(12), at, fresh);
        Put(13, d.Strain.ZZ + jet.Carried(13), at, fresh);
        Put(14, d.Gamma.X + jet.Carried(14), at, fresh);
        Put(15, d.Gamma.Y + jet.Carried(15), at, fresh);
        Put(16, d.Gamma.Z + jet.Carried(16), at, fresh);
        Put(17, d.Theta + jet.Carried(17), at, fresh);
        Put(18, d.Lapse + jet.Carried(18), at, fresh);
        Put(19, d.Shift.X + jet.Carried(19), at, fresh);
        Put(20, d.Shift.Y + jet.Carried(20), at, fresh);
        Put(21, d.Shift.Z + jet.Carried(21), at, fresh);
    }

    /// <summary>気体の変化。</summary>
    private void Flow(int i, int j, int k, V ay, V az, V fresh)
    {
        var (at, ax, none) = (shape.At(i, j, k), axis.At(shape.Line + i), V.Of(0f));
        // 流れを求めるのに使う範囲に、埋めた気体しか無い所は、変わらない。
        var there = GasRate<V>.Densest(stage, shape, at) + shape.Floor * -1.001f;
        if (V.Below(there))
        {
            for (var q = 0; q < 5; q++)
                Put(SpacetimeSolver.Kept + q, none, at, fresh);
            return;
        }
        // 2回の微分は使わない。
        var d = GasRate<V>.Of(stage, new Near<V, S>(stage, shape, at, ax, ay, az, none, none, none), shape, at, new(ax, ay, az));
        Put(SpacetimeSolver.Kept, V.Choose(there, d.Mass, none), at, fresh);
        Put(SpacetimeSolver.Kept + 1, V.Choose(there, d.Push.X, none), at, fresh);
        Put(SpacetimeSolver.Kept + 2, V.Choose(there, d.Push.Y, none), at, fresh);
        Put(SpacetimeSolver.Kept + 3, V.Choose(there, d.Push.Z, none), at, fresh);
        Put(SpacetimeSolver.Kept + 4, V.Choose(there, d.Energy, none), at, fresh);
    }

    /// <summary>x の向きの1行について、1つの量の微分を row へ書く。</summary>
    /// <param name="size">一度に計算する数。</param>
    /// <param name="y">y の向きの番号の微分 dη/dy と、その2回目。z も同じ。</param>
    public void Differ(int part, int j, int k, S row, int size, (V First, V Second) y, (V First, V Second) z)
    {
        var (n, end) = (shape.Line, shape.N);
        var (c, slot) = (part * shape.Part + shape.At(0, j, k), 3 * part * n);
        // x の向きの微分をもう一度とるので、y と z の向きの微分は、両端で2つずつ広く求める。
        for (var step = 1; step < end - 1; step += size)
        {
            var i = Math.Min(step, end - 1 - size);
            row.Put(slot + n + i, y.First * Near<V, S>.Slope(stage, c + i, shape.Row));
            row.Put(slot + 2 * n + i, z.First * Near<V, S>.Slope(stage, c + i, shape.Plane));
        }
        for (var step = 3; step < end - 3; step += size)
        {
            var i = Math.Min(step, end - 3 - size);
            row.Put(slot + i, axis.At(n + i) * Near<V, S>.Slope(stage, c + i, 1));
        }
        Carry(part, c, row, size, y.First, z.First);
        if (part < SpacetimeSolver.Bend || part >= SpacetimeSolver.Lapse)
            Curves(part, c, row, size, y, z);
    }

    private void Carry(int part, int c, S row, int size, V y, V z)
    {
        var (n, end) = (shape.Line, shape.N);
        var shift = (SpacetimeSolver.Shift - part) * shape.Part + c;
        var smoothing = shape.Smoothing;
        for (var step = 3; step < end - 3; step += size)
        {
            var i = Math.Min(step, end - 3 - size);
            row.Put((RowJet<V, S>.Carries + part) * n + i,
                Near<V, S>.Along(stage, c + i, 1, axis.At(n + i), stage.At(shift + i), smoothing)
                + Near<V, S>.Along(stage, c + i, shape.Row, y, stage.At(shift + shape.Part + i), smoothing)
                + Near<V, S>.Along(stage, c + i, shape.Plane, z, stage.At(shift + 2 * shape.Part + i), smoothing));
        }
    }

    private void Curves(int part, int c, S row, int size, (V First, V Second) y, (V First, V Second) z)
    {
        var (n, end) = (shape.Line, shape.N);
        var (first, slot) = (3 * part * n, (RowJet<V, S>.Seconds + 6 * RowJet<V, S>.Order(part)) * n);
        V yy = y.First * y.First, zz = z.First * z.First, yz = y.First * z.First, by = y.Second / y.First, bz = z.Second / z.First;
        for (var step = 3; step < end - 3; step += size)
        {
            var i = Math.Min(step, end - 3 - size);
            var ax = axis.At(n + i);
            row.Put(slot + i, ax * ax * Near<V, S>.Curve(stage, c + i, 1) + axis.At(2 * n + i) / ax * row.At(first + i));
            row.Put(slot + n + i, ax * Near<V, S>.Slope(row, first + n + i, 1));
            row.Put(slot + 2 * n + i, ax * Near<V, S>.Slope(row, first + 2 * n + i, 1));
            row.Put(slot + 3 * n + i, yy * Near<V, S>.Curve(stage, c + i, shape.Row) + by * row.At(first + n + i));
            row.Put(slot + 5 * n + i, zz * Near<V, S>.Curve(stage, c + i, shape.Plane) + bz * row.At(first + 2 * n + i));
        }
        for (var step = 3; step < end - 3; step += size)
        {
            var i = Math.Min(step, end - 3 - size);
            row.Put(slot + 4 * n + i, yz * Near<V, S>.Cross(stage, c + i, shape.Row, shape.Plane));
        }
    }

    /// <summary>端では、どの量も「1/r で弱まりながら、外へ進む波」とみなす。まとめて計算する時は、x の端の3層を含めない。</summary>
    /// <param name="y">y の位置と、番号の微分。z も同じ。</param>
    public void Outer(int i, int j, int k, (V Place, V First) y, (V Place, V First) z, V fresh)
    {
        var (n, at) = (shape.Line, shape.At(i, j, k));
        var x = axis.At(i);
        var scale = V.Of(-1f) / V.Sqrt(x * x + y.Place * y.Place + z.Place * z.Place);
        V ax = x * axis.At(n + i), ay = y.Place * y.First, az = z.Place * z.First;
        for (var q = 0; q < SpacetimeSolver.Parts; q++)
        {
            // α、K、χ は光の √2 倍、ほかは光の速さで伝わる。
            var speed = q == SpacetimeSolver.Lapse || q == SpacetimeSolver.Bend || q == SpacetimeSolver.Chi ? 1.41421356f : 1f;
            var c = q * shape.Part + at;
            Put(q, scale * (ax * Side(c, 1, i, shape.N) + ay * Side(c, shape.Row, j, shape.NY) + az * Side(c, shape.Plane, k, shape.NZ) + stage.At(c)) * speed, at, fresh);
        }
        // 気体は、端まで届かないとみなす。
        for (var q = SpacetimeSolver.Kept; q < shape.Slots - 5; q++)
            Put(q, V.Of(0f), at, fresh);
    }

    /// <summary>端の近くの1回の微分。内側だけの値を使う2次の差分。</summary>
    private V Side(int c, int stride, int i, int count) =>
        i >= count - 3 ? stage.At(c) * 1.5f - stage.At(c - stride) * 2f + stage.At(c - 2 * stride) * 0.5f
        : i < 3 ? stage.At(c) * -1.5f + stage.At(c + stride) * 2f - stage.At(c + 2 * stride) * 0.5f
        : (stage.At(c + stride) - stage.At(c - stride)) * 0.5f;
}

/// <summary>時空のソルバのカーネルと、その中身。</summary>
internal static class SpacetimeKernels
{
    private const float third = 1f / 3f;

    /// <summary>margin 個の端の層より内側か。対称な面の側では、面の向こうの3層だけを除く。</summary>
    public static bool Inside(SpacetimeShape s, int i, int j, int k, int margin) =>
        i >= (s.MirrorX != 0 ? 3 : margin) && j >= (s.MirrorY != 0 ? 3 : margin) && k >= (s.MirrorZ != 0 ? 3 : margin) && i < s.N - margin && j < s.NY - margin && k < s.NZ - margin;

    public static void Derive(Index1D block, SpacetimeShape s, float weight, float reach, ArrayView<float> axis, ArrayView<float> now, ArrayView<float> stage, ArrayView<float> sum, ArrayView<float> next)
    {
        int n = s.Line, plane = s.N * s.NY;
        var step = new SpacetimeStage<One, ViewSource>(s, weight, reach, new(axis), new(now), new(stage), new(sum), new(next));
        var end = XMath.Min((block + 1) * s.Block, s.N * s.NY * s.NZ);
        for (int c = block * s.Block; c < end; c++)
        {
            int i = c % s.N, j = c / s.N % s.NY, k = c / plane;
            if (Inside(s, i, j, k, 3))
                step.Inner(i, j, k);
            else if (Inside(s, i, j, k, 0))
                step.Outer(i, j, k, (new(axis[3 * n + j]), new(axis[4 * n + j])), (new(axis[6 * n + k]), new(axis[7 * n + k])), new(0f));
        }
    }

    public static void Restore(Index1D block, SpacetimeShape s, ArrayView<float> u)
    {
        var plane = s.N * s.NY;
        var end = XMath.Min((block + 1) * s.Block, s.N * s.NY * s.NZ);
        for (int c = block * s.Block; c < end; c++)
        {
            var at = s.At(c % s.N, c / s.N % s.NY, c / plane);
            Restore<One, ViewSource>(new(u), s.Part, at);
            if (s.Slots > SpacetimeSolver.Parts)
                GasRate<One>.Recover(new ViewSource(u), s, at);
        }
    }

    /// <summary>計量の体積を 1、曲率の跡を 0 に戻し、χ と α が 0 より下へ行かないようにする。</summary>
    public static void Restore<V, S>(S u, int part, int c) where V : struct, ILane<V> where S : struct, ISource<V>
    {
        V a = u.At(part + c), b = u.At(2 * part + c), d = u.At(3 * part + c), e = u.At(4 * part + c), f = u.At(5 * part + c), h = u.At(6 * part + c);
        // 行列式 − 1 を、桁落ちしない形で求める。1段の間のずれは小さいので、−1/3 乗は級数で足りる。
        V eh = e * h - f * f, bh = b * h - f * d, bf = b * f - e * d;
        var excess = a + e + h + (a * e - b * b) + (a * h - d * d) + eh + a * eh - b * bh + d * bf;
        var change = excess * ((excess * ((excess * (-14f / 81f)) + 2f / 9f)) + -third);
        a += change * (a + 1f);
        b += change * b;
        d += change * d;
        e += change * (e + 1f);
        f += change * f;
        h += change * (h + 1f);
        var g = new Sym<V>(a, b, d, e, f, h).Raised();
        var k = new Sym<V>(u.At(8 * part + c), u.At(9 * part + c), u.At(10 * part + c), u.At(11 * part + c), u.At(12 * part + c), u.At(13 * part + c));
        k -= g * (Sym<V>.Sum(k, g.Inverse()) * third);
        u.Put(part + c, a);
        u.Put(2 * part + c, b);
        u.Put(3 * part + c, d);
        u.Put(4 * part + c, e);
        u.Put(5 * part + c, f);
        u.Put(6 * part + c, h);
        u.Put(8 * part + c, k.XX);
        u.Put(9 * part + c, k.XY);
        u.Put(10 * part + c, k.XZ);
        u.Put(11 * part + c, k.YY);
        u.Put(12 * part + c, k.YZ);
        u.Put(13 * part + c, k.ZZ);
        var least = V.Of(1e-5f - 1f);
        V chi = u.At(c), lapse = u.At(SpacetimeSolver.Lapse * part + c);
        u.Put(c, V.Choose(chi - least, chi, least));
        u.Put(SpacetimeSolver.Lapse * part + c, V.Choose(lapse - least, lapse, least));
    }

    public static void Mirror(Index1D plane, SpacetimeShape s, int direction, ArrayView<float> u) => Mirror<One, ViewSource>(new(u), s, direction, plane);

    /// <summary>裏返しに対称な面の向こう側を埋める。</summary>
    public static void Mirror<V, S>(S u, SpacetimeShape s, int direction, int plane) where V : struct, ILane<V> where S : struct, ISource<V>
    {
        var stride = direction == 0 ? 1 : direction == 1 ? s.Row : s.Plane;
        var (a, b) = (direction == 2 ? s.Row : s.Plane, direction == 0 ? s.Row : 1);
        var length = direction == 0 ? s.NY : s.N;
        for (var q = 0; q < s.Slots; q++)
        {
            var sign = Sign(q, direction);
            for (var i = 0; i < length; i++)
            {
                var line = q * s.Part + plane * a + i * b;
                for (var g = 0; g < 3; g++)
                    u.Put(line + g * stride, u.At(line + (5 - g) * stride) * sign);
            }
        }
    }

    /// <summary>裏返した時の符号。その向きの添字を1つだけ持つ成分は、逆になる。</summary>
    public static float Sign(int part, int direction)
    {
        var tensor = part >= 1 && part <= 6 ? part - 1 : part >= 8 && part <= 13 ? part - 8 : -1;
        if (tensor >= 0)
        {
            // xy は x と y、xz は x と z、yz は y と z で逆になる。
            var odd = tensor == 1 ? direction != 2 : tensor == 2 ? direction != 1 : tensor == 4 && direction != 0;
            return odd ? -1f : 1f;
        }
        var vector = part >= 14 && part <= 16 ? part - 14 : part >= 19 && part <= 21 ? part - 19 : part >= 23 && part <= 25 ? part - 23 : part >= 28 && part <= 30 ? part - 28 : -1;
        return vector == direction ? -1f : 1f;
    }
}
