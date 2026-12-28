using System.Runtime.CompilerServices;
using ILGPU;
using ILGPU.Algorithms;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>面のある所から見た、光る面の広がり。1つの所につき1回だけ求め、そこから飛ばす光線で使い回す。</summary>
public struct LightView
{
    /// <summary>光る物体の単位形状の座標での、見ている所。</summary>
    public Float3 At;
    /// <summary>直方体では、X・Y・Z に垂直な面のうち見えている面の立体角。円柱と円錐では、側面（X）と底面（Y）を選ぶ割合。</summary>
    public Float3 Parts;
    /// <summary>メッシュの三角形を面の向きで分けた組（<see cref="AreaLight.Sort"/>）を選ぶ割合。1組を8ビットの整数で表し、4組ずつ詰める。</summary>
    public uint Share0, Share1, Share2, Share3, Share4, Share5;
    /// <summary>選ぶ割合の合計。</summary>
    public uint Shares;

    public readonly uint Share(int group)
    {
        var four = group / 4;
        var pack = four == 0 ? Share0 : four == 1 ? Share1 : four == 2 ? Share2 : four == 3 ? Share3 : four == 4 ? Share4 : Share5;
        return pack >> group % 4 * 8 & 255u;
    }
    /// <summary>円柱と円錐の側面のうち、見えている範囲。中心の方位角と、その両側の角。</summary>
    public float Azimuth, Range;
    /// <summary>光る面の上の点へ向けて飛ばす光線と、面の上側のあらゆる向きへ飛ばす光線の数。</summary>
    public int Points, Around;
}

/// <summary>面から光る面へ飛ばす、1本の光線。</summary>
/// <param name="weight">この光線が運ぶ光の量。面の傾きは含まない。すべての光線の、これと傾きの余弦との積の和が、照らす光の量になる。</param>
/// <remarks>整数の Reaches は、ILGPU 1.5.3 がこの型とほかの型を取り違えないように、並びを変える役目も持つ（<see cref="KerrRay"/> と同じ）。</remarks>
public readonly struct LightRay(Float3 to, float distance, float weight)
{
    public readonly Float3 To = to;
    /// <summary>光る面に当たれば 1。</summary>
    public readonly int Reaches = weight > 0f ? 1 : 0;
    public readonly float Distance = distance, Weight = weight;
}

/// <summary>物体の形のまま光る光源。どの点からも、どの向きにも同じ輝度の光が出る。</summary>
/// <remarks>
/// 照らす光の量は、光る面が見える範囲の立体角の積分になる。これを、乱数でずらした、むらの少ない点の列（Sobol 列）で選んだ光線の和で求める。
/// 光線ごとに、間に物があるかを調べるので、影の縁のぼけは、光源の大きさと距離から決まる。見積もりに偏りはなく、光線を増やすほど正しい値に近づく。
/// </remarks>
public static class AreaLight
{
    /// <summary>これより狭い立体角では、式の桁落ちを避けて、面積で選ぶ。</summary>
    private const float Narrow = 0.02f;

    /// <summary>光る面に当たる光線の数。面が多いシーンでは、合計が増えすぎないように減らす。</summary>
    public static int Rays(int lights, int most)
    {
        var rays = most;
        while (rays > 4 && rays * lights > most * 2)
            rays /= 2;
        return rays;
    }

    /// <summary>表面積と、そのうち側面（円柱、円錐）の面積。長さ half は、単位形状の軸ごとの半分の大きさ。</summary>
    public static (double Total, double Side) Area(ShapeKind kind, Vector3D half, double minor)
    {
        const int steps = 128;
        var (a, b, c) = (half.X, half.Y, half.Z);
        // 単位形状の面の向き（長さは面積）を、伸び縮みさせた後の面積に直す。
        double Size(double x, double y, double z) => new Vector3D(x * b * c, y * c * a, z * a * b).Length;
        double Around(Func<double, double, double> size) => Enumerable.Range(0, steps).Sum(i => size(Math.Cos((i + 0.5) * 2 * Math.PI / steps), Math.Sin((i + 0.5) * 2 * Math.PI / steps))) * 2 * Math.PI / steps;
        double Along(Func<double, double> size) => Enumerable.Range(0, steps).Sum(i => size(-1 + (i + 0.5) * 2 / steps)) * 2 / steps;
        var side = kind switch
        {
            ShapeKind.Cylinder => 2 * Around((x, y) => Size(x, y, 0)),
            ShapeKind.Cone => 0.5 * Around((x, y) => Size(2 * x, 2 * y, 1)),
            _ => 0,
        };
        return (kind switch
        {
            ShapeKind.Sphere => Along(z => Around((x, y) => Size(x * Math.Sqrt(1 - z * z), y * Math.Sqrt(1 - z * z), z))),
            ShapeKind.Box => 8 * (a * b + b * c + c * a),
            ShapeKind.Cylinder => side + 2 * Math.PI * a * b,
            ShapeKind.Cone => side + Math.PI * a * b,
            ShapeKind.Torus => Around((u, v) => minor * (1 + minor * u) * Around((x, y) => Size(u * x, u * y, v))),
            _ => throw new ArgumentOutOfRangeException(nameof(kind)),
        }, side);
    }

    /// <summary>メッシュの組ごとに持つ値の数: 始めの番号、面積、面積で重み付けした向き（3つ）と中心（3つ）。</summary>
    private const int GroupSize = 8;
    private const int Groups = 24;

    /// <summary>
    /// メッシュの三角形を、向きの近いものどうしの24組（最も近い軸の6通りと、残りの2軸の符号の4通り）に分け、組と、組の中での面積の累計を table に加える。
    /// 見ている所を向く組から多く選べるので、同じ数の光線でも、ざらつきが少なくなる。
    /// </summary>
    /// <param name="size">単位形状の軸ごとの半分の大きさ。</param>
    /// <returns>表面積と、選べる三角形の数（面積の無い物を除く）。</returns>
    public static (double Area, int Count) Sort(IReadOnlyList<TriangleData> triangles, Vector3D size, List<float> table)
    {
        Vector3D Sized(Float3 v) => new(v.X * size.X, v.Y * size.Y, v.Z * size.Z);
        var faces = triangles.Select((t, i) =>
        {
            var normal = Vector3D.Cross(Sized(t.E1), Sized(t.E2)) * 0.5;
            return (Index: i, Normal: normal, Area: normal.Length, Middle: Sized(t.A) + (Sized(t.E1) + Sized(t.E2)) * (1.0 / 3), Group: Group(Float3.From(normal * (1 / Math.Max(normal.Length, 1e-300)))));
        }).ToList();
        // 裏返しに作られたメッシュでは、体積が負になる。
        var sign = faces.Sum(f => Vector3D.Dot(f.Middle, f.Normal)) < 0 ? -1 : 1;
        var (first, start) = (table.Count, 0);
        var groups = Enumerable.Range(0, Groups).Select(g => faces.Where(f => f.Group == g && f.Area > 0).ToList()).ToList();
        foreach (var group in groups)
        {
            var area = group.Sum(f => f.Area);
            var normal = group.Aggregate(Vector3D.Zero, (sum, f) => sum + f.Normal * sign);
            var middle = group.Aggregate(Vector3D.Zero, (sum, f) => sum + f.Middle * (f.Area / area));
            table.AddRange([start, (float)area, (float)normal.X, (float)normal.Y, (float)normal.Z, (float)middle.X, (float)middle.Y, (float)middle.Z]);
            start += group.Count;
        }
        foreach (var group in groups)
        {
            var (sum, area) = (0.0, group.Sum(f => f.Area));
            foreach (var face in group)
                table.AddRange([(float)((sum += face.Area) / area), face.Index]);
        }
        return (faces.Sum(f => f.Area), start);
    }

    /// <summary>長さ1の向き n の組の番号。</summary>
    /// <remarks>軸に沿う面や 45° の面が、丸め誤差で違う組に入らないよう、境目を少しずらす。</remarks>
    private static int Group(Float3 n)
    {
        var (x, y, z) = (XMath.Abs(n.X), XMath.Abs(n.Y) * 1.017f, XMath.Abs(n.Z) * 1.031f);
        var axis = x >= y && x >= z ? 0 : y >= z ? 1 : 2;
        var (main, a, b) = axis == 0 ? (n.X, n.Y, n.Z) : axis == 1 ? (n.Y, n.Z, n.X) : (n.Z, n.X, n.Y);
        return axis + (main < 0f ? 3 : 0) + (a < 0.0237f ? 6 : 0) + (b < 0.0191f ? 12 : 0);
    }

    /// <summary>メッシュの組の、見える広さの見込み。見えないはずの組も、わずかに選ぶ（向きの揃わない面を見落とさないため）。</summary>
    /// <param name="at">見ている所。物体の向きに合わせ、大きさは変えない座標。</param>
    private static float Likely(LightData light, Float3 at, int group, ArrayView<float> table)
    {
        var i = light.FirstArea + group * GroupSize;
        var area = table[i + 1];
        if (!(area > 0f))
            return 0f;
        var to = at - new Float3(table[i + 5], table[i + 6], table[i + 7]);
        // 広い組のすぐそばで、割合が大きくなりすぎないようにする。
        var square = to.LengthSquared() + area * 0.1f;
        var normal = new Float3(table[i + 2], table[i + 3], table[i + 4]);
        var facing = Float3.Dot(normal, to) / XMath.Sqrt(square);
        // 面の向きが散らばった組では、平均の向きが横を向いていても、一部の面はこちらを向く。散らばりを正規分布とみなした時の見込み。
        var scatter = XMath.Max(0f, area * area - normal.LengthSquared()) * 0.32f;
        return (0.5f * (facing + XMath.Sqrt(facing * facing + scatter)) + area * 0.02f) / square;
    }

    /// <summary>first 番目から4つの組の、選ぶ割合。面のある組は、どれも 0 にしない。</summary>
    private static uint Packed(LightData light, Float3 at, int first, float most, ArrayView<float> table)
    {
        var pack = 0u;
        for (var k = 0; k < 4; k++)
            pack |= (uint)XMath.Min(255f, XMath.Ceiling(Likely(light, at, first + k, table) / most * 254f)) << k * 8;
        return pack;
    }

    /// <summary>光る面が見える範囲を求める。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    public static LightView See(LightData light, Float3 start, ArrayView<float> table)
    {
        var from = start - light.Vector;
        var view = new LightView { At = light.ToLocal(from), Points = light.Rays };
        var o = view.At;
        if (light.Shape == ShapeKind.Box)
        {
            view.Parts = new(Angle(light, start, 0, o), Angle(light, start, 1, o), Angle(light, start, 2, o));
            return view;
        }
        if (light.Shape == ShapeKind.Sphere)
            return view;
        if (light.Shape == ShapeKind.Cylinder || light.Shape == ShapeKind.Cone)
        {
            var away = XMath.Sqrt(o.X * o.X + o.Y * o.Y);
            // 側面のうち、見ている所の側を向くのは、方位角の差の余弦がこの値より大きい所。
            var least = (light.Shape == ShapeKind.Cylinder ? 1f : (1f - o.Z) * 0.5f) / XMath.Max(away, 1e-12f);
            view.Range = XMath.Acos(XMath.Clamp(least, -1f, 1f));
            view.Azimuth = XMath.Atan2(o.Y, o.X);
            var bottom = o.Z < -1f || light.Shape == ShapeKind.Cylinder && o.Z > 1f;
            // 側面と底面を選ぶ割合を、見える広さの見込みに比例させる。
            var z = light.AxisZ * ((o.Z > 0f ? 1f : -1f) / light.AxisZ.Length());
            var (toSide, toBase) = (from, from - z * light.AxisZ.Length());
            var (square, below) = (toSide.LengthSquared(), toBase.LengthSquared());
            var lean = Float3.Dot(toSide, z);
            var sideways = XMath.Sqrt(XMath.Max(0f, 1f - lean * lean / square)) * XMath.Min(1f, view.Range * 2f / XMath.PI) + view.Range * 0.05f;
            view.Parts = new(
                light.Side / XMath.PI * sideways / (square + light.Side * 0.1f),
                bottom ? light.Base * (Float3.Dot(toBase, z) / XMath.Sqrt(below + light.Base * 0.1f) + 0.03f) / (below + light.Base * 0.1f) : 0f,
                0f);
        }
        if (light.Shape == ShapeKind.Mesh)
        {
            var at = light.Along(from);
            var most = 0f;
            for (var g = 0; g < Groups; g++)
                most = XMath.Max(most, Likely(light, at, g, table));
            (view.Share0, view.Share1, view.Share2, view.Share3, view.Share4, view.Share5) = (Packed(light, at, 0, most, table), Packed(light, at, 4, most, table), Packed(light, at, 8, most, table), Packed(light, at, 12, most, table), Packed(light, at, 16, most, table), Packed(light, at, 20, most, table));
            for (var g = 0; g < Groups; g++)
                view.Shares += view.Share(g);
        }
        // 近くでは、面の上の点を選ぶだけだと、すぐそばの点を選んだ時に値が跳ね上がる。向きを選ぶ光線と組み合わせて抑える。
        // 細い輪には、向きを選ぶ光線はほとんど当たらない。
        if (from.LengthSquared() < 4f * light.Reach * light.Reach && !(light.Shape == ShapeKind.Torus && light.Minor < 0.2f))
        {
            view.Around = light.Rays / 2;
            view.Points = light.Rays - view.Around;
        }
        return view;
    }

    /// <summary>start から、長さ1の n を法線とする面の上側へ飛ばす、k 本目の光線。光る面に当たらなければ、Reaches は 0。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    public static LightRay Ray(LightData light, LightView view, Float3 start, Float3 n, int k, uint seed, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> table)
    {
        var around = k >= view.Points;
        var (u, v) = Spread(around ? k - view.Points : k, around ? Mixed(seed + 7u) : seed);
        if (light.Shape == ShapeKind.Sphere)
            return ToSphere(light, view.At, u, v);
        if (light.Shape == ShapeKind.Box)
            return ToBox(light, view, start, u, v);

        Float3 to, normal;
        float distance, density;
        if (around)
        {
            // 傾きの余弦に比例して向きを選ぶ。
            var (x, y) = (XMath.Sqrt(u) * XMath.Cos(2f * XMath.PI * v), XMath.Sqrt(u) * XMath.Sin(2f * XMath.PI * v));
            to = Turned(n, x, y, XMath.Sqrt(XMath.Max(0f, 1f - u)));
            var hit = Intersection.Intersect(light.AsShape(start), to, nodes, triangles);
            if (!(hit.T < Intersection.Miss))
                return default;
            distance = hit.T;
            (normal, density) = Surface(light, view, view.At + light.ToLocal(to * distance), hit.Normal, table);
        }
        else
        {
            var (at, facing) = Point(light, view, u, v, triangles, table);
            (normal, density) = Surface(light, view, at, facing, table);
            to = light.ToWorld(at - view.At);
            distance = to.Length();
            to *= 1f / distance;
        }
        var cos = -Float3.Dot(normal, to);
        // メッシュは、面の表裏が揃っているとは限らないので、向きでは決めず、手前の面に遮られるかで決める。
        if (light.Shape == ShapeKind.Mesh)
            cos = XMath.Abs(cos);
        if (!(cos > 0f) || !(density > 0f) || !(distance > 0f))
            return default;
        if (!around && (light.Shape == ShapeKind.Mesh || light.Shape == ShapeKind.Torus))
        {
            // へこんだ所や裏側は、自分の手前の部分に隠れる。
            var near = distance - (light.Reach * 1e-3f + distance * 2e-6f);
            if (Intersection.Intersect(light.AsShape(start), to, nodes, triangles, near, any: true).T < near)
                return default;
        }
        // 2通りの選び方の、どちらでもこの向きが選ばれうる。それぞれの選ばれやすさの和で割ると、偏りなく合わせられる。
        var chance = view.Points * density * distance * distance / cos + view.Around * XMath.Max(0f, Float3.Dot(n, to)) / XMath.PI;
        return new(to, distance, light.Radiance / chance);
    }

    /// <summary>p のビットから決まる乱数の種。同じ所には、いつも同じ光線を飛ばす。</summary>
    public static uint Seed(Float3 p, int light) =>
        Mixed(Interop.FloatAsInt(p.X) + Mixed(Interop.FloatAsInt(p.Y) + Mixed(Interop.FloatAsInt(p.Z) + (uint)light * 0x9E3779B9u)));

    internal static uint Mixed(uint x)
    {
        x = (x ^ x >> 16) * 0x7feb352du;
        x = (x ^ x >> 15) * 0x846ca68bu;
        return x ^ x >> 16;
    }

    /// <summary>正方形をむらなく埋める点の列（Sobol 列の始めの2次元）を、種ごとに違う形にずらしたもの。</summary>
    internal static (float U, float V) Spread(int k, uint seed)
    {
        var (a, b) = (0u, 0u);
        var (one, two) = (0x80000000u, 0x80000000u);
        for (var i = (uint)k; i != 0u; i >>= 1)
        {
            a ^= (i & 1u) * one;
            b ^= (i & 1u) * two;
            one >>= 1;
            two ^= two >> 1;
        }
        return ((int)((a ^ Mixed(seed + 1u)) >> 8) * (1f / (1 << 24)), (int)((b ^ Mixed(seed + 2u)) >> 8) * (1f / (1 << 24)));
    }

    /// <summary>軸 w のまわりの座標 (x, y, z) を、w を Z 軸とする向きに置いたもの。</summary>
    internal static Float3 Turned(Float3 w, float x, float y, float z)
    {
        var s = w.Z >= 0f ? 1f : -1f;
        var a = -1f / (s + w.Z);
        var b = w.X * w.Y * a;
        return new Float3(1f + s * w.X * w.X * a, s * b, -s * w.X) * x + new Float3(b, s + w.Y * w.Y * a, -w.Y) * y + w * z;
    }

    /// <summary>球とだ円体。見えている円すいの中から、立体角について一様に選ぶ。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static LightRay ToSphere(LightData light, Float3 o, float u, float v)
    {
        var square = o.LengthSquared();
        if (!(square > 1f))
            return default;
        // 1 − cos を、桁落ちしない形で求める。
        var wide = 1f / square / (1f + XMath.Sqrt(1f - 1f / square));
        var less = u * wide;
        var (cos, sin) = (1f - less, XMath.Sqrt(less * (2f - less)));
        var far = XMath.Sqrt(square);
        var d = Turned(o * (-1f / far), sin * XMath.Cos(2f * XMath.PI * v), sin * XMath.Sin(2f * XMath.PI * v), cos);
        var along = far * cos - XMath.Sqrt(XMath.Max(0f, 1f - square * sin * sin));
        // だ円体は、球を伸び縮みさせたもの。向きも同じように伸び縮みし、立体角が変わる。
        var to = light.ToWorld(d);
        var length = to.Length();
        return new(to * (1f / length), along * length, light.Radiance * 2f * XMath.PI * wide * light.Volume / (length * length * length * light.Rays));
    }

    /// <summary>見ている所から見た長方形。面に沿う2つの軸 X・Y と、面へ向かう軸 Z で表す。</summary>
    /// <remarks>整数の Axis（垂直な軸の番号）は、<see cref="LightRay.Reaches"/> と同じ、並びを変える役目を持つ。</remarks>
    private struct Rectangle
    {
        public Float3 X, Y, Z;
        public int Axis;
        /// <summary>中心の座標、辺の半分の長さ、面までの距離。</summary>
        public float Cx, Cy, Hx, Hy, Depth;
    }

    private static Rectangle Face(LightData light, Float3 start, int axis, Float3 o)
    {
        var (x, y, z) = axis == 0 ? (light.AxisY, light.AxisZ, light.AxisX) : axis == 1 ? (light.AxisZ, light.AxisX, light.AxisY) : (light.AxisX, light.AxisY, light.AxisZ);
        var at = axis == 0 ? o.X : axis == 1 ? o.Y : o.Z;
        var (hx, hy, hz) = (x.Length(), y.Length(), z.Length());
        (x, y, z) = (x * (1f / hx), y * (1f / hy), z * ((at > 0f ? -1f : 1f) / hz));
        var middle = light.Vector - start;
        return new() { X = x, Y = y, Z = z, Axis = axis, Cx = Float3.Dot(middle, x), Cy = Float3.Dot(middle, y), Hx = hx, Hy = hy, Depth = (XMath.Abs(at) - 1f) * hz };
    }

    /// <summary>長方形の角を挟む面の傾き（余弦）。</summary>
    private static float Slope(float x, float depth) => x / XMath.Sqrt(x * x + depth * depth);

    private static float Bend(float a, float b) => XMath.Acos(XMath.Clamp(-a * b, -1f, 1f));

    /// <summary>直方体の、軸 axis に垂直な面のうち見えている面の立体角。どちらも見えなければ 0。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static float Angle(LightData light, Float3 start, int axis, Float3 o)
    {
        var face = Face(light, start, axis, o);
        var (cx, cy, hx, hy, depth) = (face.Cx, face.Cy, face.Hx, face.Hy, face.Depth);
        if (!(depth > 0f))
            return 0f;
        var (a, b, c, d) = (-Slope(cy - hy, depth), Slope(cx + hx, depth), Slope(cy + hy, depth), -Slope(cx - hx, depth));
        var angle = Bend(a, b) + Bend(b, c) + Bend(c, d) + Bend(d, a) - 2f * XMath.PI;
        if (angle > Narrow)
            return angle;
        var square = cx * cx + cy * cy + depth * depth;
        return XMath.Min(Narrow, 4f * hx * hy * depth / (square * XMath.Sqrt(square)));
    }

    /// <summary>直方体。見えている面を立体角に比例して選び、その面の中から立体角について一様に選ぶ（Ureña ほか 2013）。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static LightRay ToBox(LightData light, LightView view, Float3 start, float u, float v)
    {
        var parts = view.Parts;
        var total = parts.X + parts.Y + parts.Z;
        if (!(total > 0f))
            return default;
        var (at, axis, part) = (u * total, 0, parts.X);
        if (at >= parts.X && parts.Y + parts.Z > 0f)
        {
            (at, axis, part) = (at - parts.X, 1, parts.Y);
            if (at >= parts.Y && parts.Z > 0f)
                (at, axis, part) = (at - parts.Y, 2, parts.Z);
        }
        if (!(part > 0f))
            return default;
        u = XMath.Clamp(at / part, 0f, 1f);
        var face = Face(light, start, axis, view.At);
        var (cx, cy, hx, hy, depth) = (face.Cx, face.Cy, face.Hx, face.Hy, face.Depth);
        float x, y;
        var narrow = part <= Narrow;
        if (narrow)
            (x, y) = (cx + (2f * u - 1f) * hx, cy + (2f * v - 1f) * hy);
        else
        {
            var (a, b, c, d) = (-Slope(cy - hy, depth), Slope(cx + hx, depth), Slope(cy + hy, depth), -Slope(cx - hx, depth));
            var turn = u * part + 2f * XMath.PI - Bend(c, d) - Bend(d, a);
            var f = (XMath.Cos(turn) * a - c) / XMath.Sin(turn);
            var cu = XMath.Clamp((f > 0f ? 1f : -1f) / XMath.Sqrt(f * f + a * a), -1f, 1f);
            x = XMath.Clamp(cu * depth / XMath.Sqrt(XMath.Max(1e-12f, 1f - cu * cu)), cx - hx, cx + hx);
            var side = XMath.Sqrt(x * x + depth * depth);
            var (low, high) = (cy - hy, cy + hy);
            (low, high) = (low / XMath.Sqrt(side * side + low * low), high / XMath.Sqrt(side * side + high * high));
            var h = low + v * (high - low);
            y = XMath.Clamp(h * side / XMath.Sqrt(XMath.Max(1e-12f, 1f - h * h)), cy - hy, cy + hy);
        }
        var to = face.X * x + face.Y * y + face.Z * depth;
        var distance = to.Length();
        var angle = narrow ? 4f * hx * hy * depth / (distance * distance * distance) * total / part : total;
        return new(to * (1f / distance), distance, light.Radiance * angle / light.Rays);
    }

    /// <summary>トーラスの管を輪切りにした円のうち、o から見える範囲。中心の角（X）と、その両側の角（Y）。</summary>
    /// <param name="cos">o と輪切りの面の、方位角の差の余弦。</param>
    private static Float3 Tube(LightData light, Float3 o, float cos)
    {
        var side = XMath.Sqrt(o.X * o.X + o.Y * o.Y) * cos - 1f;
        return new(XMath.Atan2(o.Z, side), XMath.Acos(XMath.Min(1f, light.Minor / XMath.Max(1e-12f, XMath.Sqrt(side * side + o.Z * o.Z)))), 0f);
    }

    /// <summary>円柱の側面を、見ている所に近い高さほど多く選ぶための範囲。最も近い高さ（X）、軸からの距離（Y）と、下の端と上の端の角（Z と、Z に Width を足したもの）。</summary>
    /// <remarks>整数の Unused は、<see cref="LightRay.Reaches"/> と同じ、並びを変える役目だけを持つ。</remarks>
    private static (Float3 Range, float Width, int Unused) Heights(LightData light, Float3 o)
    {
        var away = XMath.Max(0.3f, XMath.Sqrt(o.X * o.X + o.Y * o.Y) - 0.7f) * XMath.Sqrt(light.AxisX.Length() * light.AxisY.Length()) / light.AxisZ.Length();
        var low = XMath.Atan((-1f - o.Z) / away);
        return (new(o.Z, away, low), XMath.Atan((1f - o.Z) / away) - low, 0);
    }

    /// <summary>光る面の上の点を選ぶ。メッシュでは、面の法線（長さは1でない）も返す。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static (Float3 At, Float3 Facing) Point(LightData light, LightView view, float u, float v, ArrayView<TriangleData> triangles, ArrayView<float> table)
    {
        var none = new Float3(0f, 0f, 0f);
        if (light.Shape == ShapeKind.Torus)
        {
            // 輪に沿っては、近い所ほど多く、管の中心までの距離の2乗に反比例して選ぶ。管のまわりでは、見えている側だけから選ぶ。
            var o = view.At;
            var (wide, twice) = (o.LengthSquared() + 1f, 2f * XMath.Sqrt(o.X * o.X + o.Y * o.Y));
            var turn = 2f * XMath.Atan(XMath.Sqrt(XMath.Max(0f, wide - twice) / (wide + twice)) * XMath.Tan(XMath.PI * (u - 0.5f)));
            var around = XMath.Atan2(o.Y, o.X) + turn;
            var facing = Tube(light, o, XMath.Cos(turn));
            var tube = facing.X + (2f * v - 1f) * facing.Y;
            var ring = 1f + light.Minor * XMath.Cos(tube);
            return (new(ring * XMath.Cos(around), ring * XMath.Sin(around), light.Minor * XMath.Sin(tube)), none);
        }
        if (light.Shape == ShapeKind.Mesh)
        {
            u *= view.Shares;
            var (group, chosen) = (0, (float)view.Share(0));
            for (var g = 1; g < Groups; g++)
            {
                var weight = (float)view.Share(g);
                var next = u >= chosen && weight > 0f;
                u -= next ? chosen : 0f;
                group = next ? g : group;
                chosen = next ? weight : chosen;
            }
            u = XMath.Clamp(u / XMath.Max(chosen, 1e-30f), 0f, 1f);
            // 組の中の面積の累計から、二分探索で三角形を選ぶ。
            var head = light.FirstArea + group * GroupSize;
            var sums = light.FirstArea + Groups * GroupSize;
            var first = (int)table[head];
            var (low, high) = (first, (group == Groups - 1 ? light.TriangleCount : (int)table[head + GroupSize]) - 1);
            while (low < high)
            {
                var middle = (low + high) / 2;
                var below = table[sums + 2 * middle] > u;
                high = below ? middle : high;
                low = below ? low : middle + 1;
            }
            var before = low > first ? table[sums + 2 * low - 2] : 0f;
            u = XMath.Clamp((u - before) / XMath.Max(table[sums + 2 * low] - before, 1e-12f), 0f, 1f);
            var triangle = triangles[light.FirstTriangle + (int)table[sums + 2 * low + 1]];
            var root = XMath.Sqrt(u);
            return (triangle.A + triangle.E1 * (root * (1f - v)) + triangle.E2 * (root * v), Float3.Cross(light.ToWorld(triangle.E1), light.ToWorld(triangle.E2)));
        }
        var (side, bottom) = (view.Parts.X, view.Parts.Y);
        var share = side / XMath.Max(side + bottom, 1e-30f);
        if (u < share)
        {
            var angle = view.Azimuth + (2f * u / share - 1f) * view.Range;
            var (x, y) = (XMath.Cos(angle), XMath.Sin(angle));
            if (light.Shape == ShapeKind.Cylinder)
            {
                var (range, width, _) = Heights(light, view.At);
                return (new(x, y, XMath.Clamp(range.X + range.Y * XMath.Tan(range.Z + v * width), -1f, 1f)), none);
            }
            var q = XMath.Sqrt(v);
            return (new(x * q, y * q, 1f - 2f * q), none);
        }
        var r = XMath.Sqrt(XMath.Clamp((u - share) / XMath.Max(1f - share, 1e-12f), 0f, 1f));
        return (new(r * XMath.Cos(2f * XMath.PI * v), r * XMath.Sin(2f * XMath.PI * v), view.At.Z > 0f ? 1f : -1f), none);
    }

    /// <summary>光る面の上の点 at での、外を向く面の向き（ワールド座標。長さは、選ぶ時の座標の1あたりの面積）と、Point がこの点を選ぶ確率の密度。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static (Float3 Normal, float Density) Surface(LightData light, LightView view, Float3 at, Float3 facing, ArrayView<float> table)
    {
        if (light.Shape == ShapeKind.Mesh)
        {
            var normal = facing.Normalized();
            var group = Group(light.Along(normal));
            return (normal, (float)view.Share(group) / view.Shares / table[light.FirstArea + group * GroupSize + 1]);
        }
        if (light.Shape == ShapeKind.Torus)
        {
            var ring = XMath.Sqrt(at.X * at.X + at.Y * at.Y);
            var k = 1f - 1f / XMath.Max(ring, 1e-12f);
            var o = view.At;
            var (wide, reach) = (o.LengthSquared() + 1f, XMath.Sqrt(o.X * o.X + o.Y * o.Y));
            var along = reach > 0f ? (o.X * at.X + o.Y * at.Y) / (reach * ring) : 1f;
            var turned = XMath.Sqrt(XMath.Max(0f, wide * wide - 4f * reach * reach)) / (2f * XMath.PI * (wide - 2f * reach * along));
            var chance = turned / (2f * XMath.Max(1e-12f, Tube(light, o, along).Y));
            return (light.Outward(new Float3(at.X * k, at.Y * k, at.Z) * ring), chance);
        }
        var total = view.Parts.X + view.Parts.Y;
        var level = light.Shape == ShapeKind.Cone ? (1f - at.Z) * 0.5f : 1f;
        var away = XMath.Sqrt(at.X * at.X + at.Y * at.Y);
        // 平らな面の上か、側面の上か。角の近くでは、面の式からのずれが小さい方とする。
        var flat = view.Parts.Y > 0f && XMath.Abs(at.Z - (view.At.Z > 0f ? 1f : -1f)) <= XMath.Abs(away - level);
        if (flat)
            return (light.Outward(new(0f, 0f, view.At.Z > 0f ? 1f : -1f)), view.Parts.Y / total / XMath.PI);
        var (x, y) = (at.X / XMath.Max(away, 1e-12f), at.Y / XMath.Max(away, 1e-12f));
        var picked = view.Parts.X / total / (2f * view.Range);
        // 円錐は (方位角, 半径の2乗) について一様に選ぶ。
        if (light.Shape == ShapeKind.Cone)
            return (light.Outward(new(x, y, 0.5f)), picked);
        var (range, width, _) = Heights(light, view.At);
        var off = (at.Z - range.X) / range.Y;
        return (light.Outward(new(x, y, 0f)), picked / (width * range.Y * (1f + off * off)));
    }
}
