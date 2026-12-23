using System.Runtime.CompilerServices;

namespace UniPhys.Physics.Fields;

/// <summary>動く時空の中の気体の式（相対論的な完全流体、Valencia 形式）。</summary>
/// <remarks>保存される量は、体積の歪み √γ を掛けて持つ。格子の境の流れは、WENO-Z 5次でつないだ両側の値から HLLE で求める。</remarks>
internal static class GasRate<V> where V : struct, ILane<V>
{
    private const float eighth = 25.1327412f;

    // ILGPU 1.5.3 は、同じ数の実数が並ぶ型を、中の構造が違っても同じ型と取り違えることがある（仕様06）。
    // ほかのカーネルの平らな型とぶつからないよう、ここの型は、中に別の構造体を持たせない。

    /// <summary>気体と一緒に動く人が測る密度と圧力、ローレンツ因子 × 速度。</summary>
    private struct Gas
    {
        public V Density, Pressure;
        private V x, y, z;

        public Triple<V> Flow
        {
            readonly get => new(x, y, z);
            set => (x, y, z) = (value.X, value.Y, value.Z);
        }
    }

    /// <summary>ある場所の時空。Lapse は α、Chi は χ。</summary>
    private struct Space
    {
        public V Chi, Lapse;
        private V x, y, z, xx, xy, xz, yy, yz, zz;

        public Triple<V> Shift
        {
            readonly get => new(x, y, z);
            set => (x, y, z) = (value.X, value.Y, value.Z);
        }

        public Sym<V> Metric
        {
            readonly get => new(xx, xy, xz, yy, yz, zz);
            set
            {
                (xx, xy, xz) = (value.XX, value.XY, value.XZ);
                (yy, yz, zz) = (value.YY, value.YZ, value.ZZ);
            }
        }
    }

    /// <summary>√γ を掛けた、保存される量か、その変化か、その流れ。</summary>
    public struct Kept
    {
        public V Mass, Energy;
        private V x, y, z;

        public Triple<V> Push
        {
            readonly get => new(x, y, z);
            set => (x, y, z) = (value.X, value.Y, value.Z);
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static V Larger(V a, V b) => V.Choose(a - b, a, b);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static V Smaller(V a, V b) => V.Choose(a - b, b, a);

    private static V Form(in Sym<V> m, in Triple<V> v) => Triple<V>.Dot(v, m * v);

    /// <summary>気体のエネルギー、圧力、運動の流れが、時空を曲げる分を足す。</summary>
    public static SpacetimeRate<V>.Change Weigh<J>(SpacetimeRate<V>.Change d, in J u, float index) where J : struct, IJet<V>
    {
        V chi = u.Value(SpacetimeSolver.Chi) + 1f, lapse = u.Value(SpacetimeSolver.Lapse) + 1f, over = V.Of(1f) / chi;
        var metric = new Sym<V>(u.Value(1), u.Value(2), u.Value(3), u.Value(4), u.Value(5), u.Value(6)).Raised();
        var flow = SpacetimeRate<V>.Vector(u, SpacetimeSolver.Gas + 1);
        var low = metric * flow;
        V square = Triple<V>.Dot(flow, low) * over, swift = square + 1f;
        V pressure = u.Value(SpacetimeSolver.Gas + 4), heavy = u.Value(SpacetimeSolver.Gas) + pressure * (index / (index - 1f));
        // E = ρhW² − p、S = ρh W²v² + 3p。
        V energy = heavy * swift - pressure, whole = heavy * square + pressure * 3f;
        d.Bend += lapse * (energy + whole) * (0.5f * eighth);
        d.Theta += lapse * energy * -eighth;
        d.Gamma += flow * (lapse * heavy * V.Sqrt(swift) * over * (-2f * eighth));
        d.Strain -= (Sym<V>.Outer(low, low) * over - metric * (square * (1f / 3f))) * (lapse * heavy * eighth);
        return d;
    }

    /// <summary>√γ = χ^(−3/2)。</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static V Volume(V chi) => V.Of(1f) / (chi * V.Sqrt(chi));

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Space Here<S>(S u, int part, int c) where S : struct, ISource<V>
    {
        Space s = default;
        s.Chi = u.At(c) + 1f;
        s.Metric = new Sym<V>(u.At(part + c), u.At(2 * part + c), u.At(3 * part + c), u.At(4 * part + c), u.At(5 * part + c), u.At(6 * part + c)).Raised();
        s.Lapse = u.At(18 * part + c) + 1f;
        s.Shift = new(u.At(19 * part + c), u.At(20 * part + c), u.At(21 * part + c));
        return s;
    }

    private static Kept Pack(in Gas g, in Space s, float index)
    {
        var over = V.Of(1f) / s.Chi;
        var low = s.Metric * g.Flow * over;
        V square = Triple<V>.Dot(g.Flow, low), swift = V.Sqrt(square + 1f), size = Volume(s.Chi);
        var hot = g.Pressure * (index / (index - 1f));
        var heavy = g.Density + hot;
        Kept k = default;
        k.Mass = size * g.Density * swift;
        k.Push = low * (size * heavy * swift);
        // ρhW² − p − ρW を、桁落ちしない形にしたもの。W² = 1 + z²、W − 1 = z² / (W + 1)。
        k.Energy = size * (g.Density * swift * square / (swift + 1f) + hot * square + g.Pressure * (1f / (index - 1f)));
        return k;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Gas Read<S>(S u, int part, int c) where S : struct, ISource<V>
    {
        Gas g = default;
        g.Density = u.At(SpacetimeSolver.Gas * part + c);
        g.Flow = new(u.At((SpacetimeSolver.Gas + 1) * part + c), u.At((SpacetimeSolver.Gas + 2) * part + c), u.At((SpacetimeSolver.Gas + 3) * part + c));
        g.Pressure = u.At((SpacetimeSolver.Gas + 4) * part + c);
        return g;
    }

    private static void Write<S>(S u, int part, int c, in Gas g, in Kept k) where S : struct, ISource<V>
    {
        c += SpacetimeSolver.Kept * part;
        u.Put(c, k.Mass);
        u.Put(c + part, k.Push.X);
        u.Put(c + 2 * part, k.Push.Y);
        u.Put(c + 3 * part, k.Push.Z);
        u.Put(c + 4 * part, k.Energy);
        u.Put(c + 5 * part, g.Density);
        u.Put(c + 6 * part, g.Flow.X);
        u.Put(c + 7 * part, g.Flow.Y);
        u.Put(c + 8 * part, g.Flow.Z);
        u.Put(c + 9 * part, g.Pressure);
    }

    /// <summary>薄すぎる所を、薄く冷たく止まった気体で埋める。</summary>
    /// <remarks>時計がほとんど止まった所は、必ず地平面の中にある。そこの気体は外へ影響しないので、密度が限りなく増える前に取り除く。</remarks>
    private static Gas Filled(in Gas g, V lapse, SpacetimeShape shape)
    {
        var there = Smaller(g.Density - V.Of(shape.Floor), lapse - V.Of(shape.Still));
        Gas f = default;
        f.Density = V.Choose(there, g.Density, V.Of(shape.Floor));
        f.Pressure = Larger(V.Choose(there, g.Pressure, V.Of(0f)), f.Density * shape.Cold);
        V none = V.Of(0f);
        f.Flow = new(V.Choose(there, g.Flow.X, none), V.Choose(there, g.Flow.Y, none), V.Choose(there, g.Flow.Z, none));
        return f;
    }

    /// <summary>密度、流れ、圧力から、保存される量を求めて書く。</summary>
    public static void Store<S>(S u, SpacetimeShape shape, int c) where S : struct, ISource<V>
    {
        var s = Here(u, shape.Part, c);
        var g = Filled(Read(u, shape.Part, c), s.Lapse, shape);
        Write(u, shape.Part, c, g, Pack(g, s, shape.Index));
    }

    /// <summary>保存される量から、密度、流れ、圧力を求める。圧力は、状態方程式と合うまでニュートン法で直す。</summary>
    public static void Recover<S>(S u, SpacetimeShape shape, int c) where S : struct, ISource<V>
    {
        var part = shape.Part;
        var s = Here(u, part, c);
        V over = s.Chi * V.Sqrt(s.Chi), one = V.Of(1f);
        var at = SpacetimeSolver.Kept * part + c;
        V mass = Larger(u.At(at) * over, V.Of(shape.Floor * 0.1f)), energy = Larger(u.At(at + 4 * part) * over, mass * shape.Cold);
        var push = new Triple<V>(u.At(at + part), u.At(at + 2 * part), u.At(at + 3 * part)) * over;
        var up = s.Metric.Inverse() * push * s.Chi;
        // 光速を超える運動量は、丸めの誤差なので縮める。
        V total = mass + energy, square = Larger(Triple<V>.Dot(push, up), V.Of(0f)), most = total * total * 0.9999f;
        var cut = V.Choose(most - square, one, V.Sqrt(most / Larger(square, V.Of(1e-36f))));
        square *= cut * cut;
        var pressure = energy * (shape.Index - 1f);
        for (var turn = 0; turn < 8; turn++)
        {
            var whole = total + pressure;
            V q = square / (whole * whole), swift = one / V.Sqrt(one - q);
            var heat = Heat(mass, energy, pressure, q, swift);
            var next = heat * mass / swift * (shape.Index - 1f);
            // f(p) = p(ρ, ε) − p の傾きは、ほぼ v² c² − 1。
            var sound = next * shape.Index / (mass / swift + next * (shape.Index / (shape.Index - 1f)));
            pressure = Larger(pressure + (next - pressure) / (one - q * sound), mass * shape.Cold * 0.01f);
        }
        var last = total + pressure;
        var w = one / V.Sqrt(one - square / (last * last));
        Gas g = default;
        g.Density = mass / w;
        g.Pressure = pressure;
        g.Flow = up * (cut * w / last);
        g = Filled(g, s.Lapse, shape);
        Write(u, part, c, g, Pack(g, s, shape.Index));
    }

    /// <summary>粒子の質量あたりの内部エネルギー (τ + D(1 − W) + p(1 − W²)) / (D W)。</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static V Heat(V mass, V energy, V pressure, V square, V swift)
    {
        var fast = swift * swift * square;
        return Larger((energy - mass * fast / (swift + 1f) - pressure * fast) / (mass * swift), V.Of(0f));
    }

    /// <summary>流れを求めるのに使う点の中で、最も大きい密度。</summary>
    public static V Densest<S>(S u, SpacetimeShape shape, int c) where S : struct, ISource<V>
    {
        c += SpacetimeSolver.Gas * shape.Part;
        var most = u.At(c);
        for (var i = 1; i <= 3; i++)
            most = Larger(Larger(Larger(most, Larger(u.At(c - i), u.At(c + i))), Larger(u.At(c - i * shape.Row), u.At(c + i * shape.Row))), Larger(u.At(c - i * shape.Plane), u.At(c + i * shape.Plane)));
        return most;
    }

    /// <summary>1点の、保存される量の時間変化。</summary>
    /// <param name="scale">向きごとの、番号の微分 dξ/dx。</param>
    public static Kept Of<S>(S u, in Near<V, S> near, SpacetimeShape shape, int c, in Triple<V> scale) where S : struct, ISource<V>
    {
        var d = Source(u, near, shape, c);
        d = Add(d, Across(u, shape, c - 1, 1, 0), scale.X);
        d = Add(d, Across(u, shape, c, 1, 0), scale.X * -1f);
        d = Add(d, Across(u, shape, c - shape.Row, shape.Row, 1), scale.Y);
        d = Add(d, Across(u, shape, c, shape.Row, 1), scale.Y * -1f);
        d = Add(d, Across(u, shape, c - shape.Plane, shape.Plane, 2), scale.Z);
        return Add(d, Across(u, shape, c, shape.Plane, 2), scale.Z * -1f);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Kept Add(in Kept a, in Kept b, V share)
    {
        Kept k = default;
        k.Mass = a.Mass + b.Mass * share;
        k.Energy = a.Energy + b.Energy * share;
        k.Push = a.Push + b.Push * share;
        return k;
    }

    private static Kept Times(in Kept a, V share)
    {
        Kept k = default;
        k.Mass = a.Mass * share;
        k.Energy = a.Energy * share;
        k.Push = a.Push * share;
        return k;
    }

    /// <summary>時空の曲がりが、気体を引く力と、気体にする仕事。</summary>
    private static Kept Source<S>(S u, in Near<V, S> near, SpacetimeShape shape, int c) where S : struct, ISource<V>
    {
        var s = Here(u, shape.Part, c);
        var g = Read(u, shape.Part, c);
        var over = V.Of(1f) / s.Chi;
        var low = s.Metric * g.Flow * over;
        V square = Triple<V>.Dot(g.Flow, low), swift = V.Sqrt(square + 1f), size = Volume(s.Chi);
        var heavy = g.Density + g.Pressure * (shape.Index / (shape.Index - 1f));
        Triple<V> chi = near.First(SpacetimeSolver.Chi), lapse = near.First(SpacetimeSolver.Lapse), f = new(g.Flow.X, g.Flow.Y, g.Flow.Z);
        // S^{ik} ∂γ_{ik} / 2。体積が 1 の計量では、圧力の分は χ の変化だけになる。
        var metric = (near.First(1) * (f.X * f.X) + near.First(4) * (f.Y * f.Y) + near.First(6) * (f.Z * f.Z)
            + (near.First(2) * (f.X * f.Y) + near.First(3) * (f.X * f.Z) + near.First(5) * (f.Y * f.Z)) * 2f) * (heavy * over)
            - chi * ((heavy * square + g.Pressure * 3f) * over);
        var shift = near.First(19) * low.X + near.First(20) * low.Y + near.First(21) * low.Z;
        V energy = heavy * (square + 1f) - g.Pressure, whole = near.Value(SpacetimeSolver.Bend) + near.Value(SpacetimeSolver.Theta) * 2f;
        var strain = new Sym<V>(near.Value(8), near.Value(9), near.Value(10), near.Value(11), near.Value(12), near.Value(13));
        Kept k = default;
        k.Mass = V.Of(0f);
        k.Push = (metric * (s.Lapse * 0.5f) + shift * (heavy * swift) - lapse * energy) * size;
        k.Energy = size * (s.Lapse * (heavy * Form(strain, f) * over + whole * (heavy * square * (1f / 3f) + g.Pressure)) - Triple<V>.Dot(f, lapse) * (heavy * swift));
        return k;
    }

    /// <summary>c と、その次の点の境を通る流れ。</summary>
    private static Kept Across<S>(S u, SpacetimeShape shape, int c, int stride, int direction) where S : struct, ISource<V>
    {
        var s = Between(u, shape.Part, c, stride);
        Gas a = Side(u, shape, c, stride), b = Side(u, shape, c + stride, -stride);
        var way = new Triple<V>(V.Of(direction == 0 ? 1f : 0f), V.Of(direction == 1 ? 1f : 0f), V.Of(direction == 2 ? 1f : 0f));
        Kept before = Pack(a, s, shape.Index), after = Pack(b, s, shape.Index);
        Triple<V> near = Speeds(a, s, way, shape.Index), far = Speeds(b, s, way, shape.Index);
        V low = Smaller(Smaller(near.X, far.X), V.Of(0f)), high = Larger(Larger(near.Y, far.Y), V.Of(0f)), share = V.Of(1f) / (high - low + 1e-12f);
        var k = Add(Times(Flux(before, a, s, way), high * share), Flux(after, b, s, way), low * share * -1f);
        V mix = high * low * share;
        return Add(Add(k, after, mix), before, mix * -1f);
    }

    /// <summary>c と、その次の点の境の時空（4次の補間）。</summary>
    private static Space Between<S>(S u, int part, int c, int s) where S : struct, ISource<V>
    {
        Space f = default;
        f.Chi = Middle(u, c, s) + 1f;
        f.Metric = new Sym<V>(Middle(u, part + c, s), Middle(u, 2 * part + c, s), Middle(u, 3 * part + c, s), Middle(u, 4 * part + c, s), Middle(u, 5 * part + c, s), Middle(u, 6 * part + c, s)).Raised();
        f.Lapse = Middle(u, 18 * part + c, s) + 1f;
        f.Shift = new(Middle(u, 19 * part + c, s), Middle(u, 20 * part + c, s), Middle(u, 21 * part + c, s));
        var least = V.Of(1e-5f);
        f.Chi = Larger(f.Chi, least);
        f.Lapse = Larger(f.Lapse, least);
        return f;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static V Middle<S>(S u, int c, int s) where S : struct, ISource<V> => (u.At(c) + u.At(c + s)) * 0.5625f - (u.At(c - s) + u.At(c + 2 * s)) * 0.0625f;

    /// <summary>c の側から見た、c と c + s の境の気体。</summary>
    private static Gas Side<S>(S u, SpacetimeShape shape, int c, int s) where S : struct, ISource<V>
    {
        var part = shape.Part;
        var at = SpacetimeSolver.Gas * part + c;
        Gas g = default;
        g.Density = Joined(u, at, s);
        g.Flow = new(Joined(u, at + part, s), Joined(u, at + 2 * part, s), Joined(u, at + 3 * part, s));
        g.Pressure = Joined(u, at + 4 * part, s);
        // 負になる時は、点の値をそのまま使う。
        V fine = Smaller(g.Density - V.Of(shape.Floor), g.Pressure);
        g.Density = V.Choose(fine, g.Density, u.At(at));
        g.Pressure = V.Choose(fine, g.Pressure, u.At(at + 4 * part));
        return g;
    }

    /// <summary>5点から、c と c + s の境の値を求める（WENO-Z、滑らかなら5次）。</summary>
    private static V Joined<S>(S u, int c, int s) where S : struct, ISource<V>
    {
        V o = u.At(c), a = u.At(c - 2 * s) - o, b = u.At(c - s) - o, d = u.At(c + s) - o, e = u.At(c + 2 * s) - o;
        // 大きさをそろえてから滑らかさを比べる。薄い気体の値をそのまま4乗すると、FP32 で表せない小ささになる。
        var scale = V.Of(1f) / (V.Sqrt(a * a + b * b + d * d + e * e) + 1e-18f);
        V p = (a - b * 2f) * scale, q = (a - b * 4f) * scale, r = (b + d) * scale, t = (b - d) * scale, x = (e - d * 2f) * scale, y = (e - d * 4f) * scale;
        V one = p * p * (13f / 12f) + q * q * 0.25f, two = r * r * (13f / 12f) + t * t * 0.25f, three = x * x * (13f / 12f) + y * y * 0.25f;
        var gap = one - three;
        gap *= gap;
        var least = V.Of(1e-5f);
        one = Weight(gap, one + least) * 0.1f;
        two = Weight(gap, two + least) * 0.6f;
        three = Weight(gap, three + least) * 0.3f;
        return o + (one * (a * 2f - b * 7f) + two * (d * 2f - b) + three * (d * 5f - e)) * (1f / 6f) / (one + two + three);
    }

    /// <summary>1 + τ² / β²。gap は τ²。</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static V Weight(V gap, V rough)
    {
        var over = V.Of(1f) / rough;
        return gap * over * over + 1f;
    }

    /// <summary>way の向きの、保存される量の流れ。</summary>
    /// <param name="way">その向きの成分だけが 1。</param>
    private static Kept Flux(in Kept kept, in Gas g, in Space s, in Triple<V> way)
    {
        var swift = V.Sqrt(Form(s.Metric, g.Flow) / s.Chi + 1f);
        V along = Triple<V>.Dot(g.Flow, way) / swift, carry = s.Lapse * along - Triple<V>.Dot(s.Shift, way), press = Volume(s.Chi) * s.Lapse * g.Pressure;
        Kept k = default;
        k.Mass = kept.Mass * carry;
        k.Energy = kept.Energy * carry + press * along;
        k.Push = kept.Push * carry + way * press;
        return k;
    }

    /// <summary>way の向きに音が伝わる、最も遅い速さ（X）と速い速さ（Y）。</summary>
    private static Triple<V> Speeds(in Gas g, in Space s, in Triple<V> way, float index)
    {
        V square = Form(s.Metric, g.Flow) / s.Chi, one = V.Of(1f), along = Triple<V>.Dot(g.Flow, way) / V.Sqrt(square + 1f);
        var sound = g.Pressure * index / (g.Density + g.Pressure * (index / (index - 1f)));
        V rest = one / (square + 1f), still = one - sound, bound = one - (one - rest) * sound;
        V middle = along * still, half = V.Sqrt(Larger(sound * rest * (Form(s.Metric.Inverse(), way) * s.Chi * bound - along * along * still), V.Of(0f)));
        V scale = s.Lapse / bound, shift = Triple<V>.Dot(s.Shift, way);
        return new(scale * (middle - half) - shift, scale * (middle + half) - shift, V.Of(0f));
    }
}
