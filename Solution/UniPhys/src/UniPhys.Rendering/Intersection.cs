using ILGPU;
using ILGPU.Algorithms;

namespace UniPhys.Rendering;

public enum ShapeKind { Sphere, Box, Cylinder, Cone, Torus, Mesh, Balls }

/// <summary>不透明な面の仕上げ。</summary>
public enum SurfaceFinish { Matte, Glossy, Metal }

/// <summary>
/// 描画する1つの物体。行 R0〜R2 と T は、カメラ中心の座標から「単位形状」の座標への変換。
/// 単位形状: 半径1の球、±1 の立方体、半径1で z=±1 の円柱、z=−1 が半径1で z=+1 が頂点の円錐、大半径1のトーラス、半径1に収まるメッシュか球の集まり。
/// </summary>
public struct ShapeData
{
    public Float3 R0, R1, R2, T;
    public Float3 Color, Emission;
    public ShapeKind Kind;
    /// <summary>トーラスの小半径（大半径を1とする）。</summary>
    public float Minor;
    public int FirstNode, NodeCount;
    /// <summary>1 なら、範囲を示すだけの物で、影を落とさない。2 なら、別の時刻の姿で、後ろが透けて見えるように重ねるだけ。</summary>
    public int IsGuide;
    /// <summary>物体を囲む球の中心（カメラが原点、注視距離が1）と、半径の2乗。</summary>
    public Float3 Center;
    public float ReachSquared;
    /// <summary>透明な物体の屈折率。不透明なら 0。</summary>
    public float Index;
    /// <summary>1 なら流体。固体と重なる所では、固体が優先する（<see cref="Media"/>）。</summary>
    public int Fluid;
    /// <summary>透明な物体の中で、光が長さ1を進む間に減る割合（指数の係数）。赤・緑・青の順。</summary>
    public Float3 Absorption;
    /// <summary>不透明な面の仕上げ。</summary>
    public SurfaceFinish Finish;
    /// <summary>つやの面の、表の塗膜の屈折率。</summary>
    public float Coat;
    /// <summary>映る面の、細かい鏡の向きの分布の幅（GGX の α）。0 なら、平らな鏡。</summary>
    public float Rough;
    /// <summary>0 でなければ、後ろの周りの光をそのまま映し、物の影だけを重ねる面。</summary>
    public int Catcher;
    /// <summary>面の色の模様（<see cref="PatternKind"/>）。無ければ 0。</summary>
    public int Pattern;
    /// <summary>模様の明暗の幅（色に対する割合）。</summary>
    public float Contrast;
    /// <summary>単位形状の半分の大きさを、模様の大きさを1として表した値。</summary>
    public Float3 Extent;
    /// <summary>模様の大きさの逆数（カメラ中心の座標）。</summary>
    public float Fineness;
    /// <summary>粗い面の反射の明るさの表の、始めの番号。</summary>
    public int AlbedoFirst;
    /// <summary>温度の色で描く時の、温度の格子の数。描かない時は 0。</summary>
    public int HeatX, HeatY, HeatZ;
    /// <summary>温度の格子の、始めの番号。</summary>
    public int HeatFirst;
    /// <summary>温度の格子の値から、熱で出る光の強さへの倍率。0 なら、光ではなく、温度を表す色で描く。</summary>
    public float Glow;
    /// <summary>カメラ中心の座標から、温度の格子の番号で表した座標への変換。整数の所が格子の真ん中。</summary>
    public Float3 H0, H1, H2, HeatOrigin;
    /// <summary>光が長さ1を進む間に、光線を逆にたどった先の時刻が過去へずれる分の、単位形状の座標での動き。止まっている物体では 0。</summary>
    public Float3 Drift;
    /// <summary>速度 ÷ 光速と、ローレンツ因子 γ。止まっている物体では、γ を 0 とする。</summary>
    public Float3 Speed;
    public float Gamma;
    /// <summary>ドップラー効果の表の、始めの番号。</summary>
    public int ShiftFirst;
    /// <summary>1 なら、形がワールド座標で同時に測ったもの。0 なら、物体に乗った人の見る形で、動く向きに縮む。</summary>
    public int InWorld;
    /// <summary>光が目に届くまでに進んだ長さがこの間にある時だけ、この動きで見える。Until が 0 なら、いつでも見える。</summary>
    public float Since, Until;
    /// <summary>この物体が出す光の番号に1を足したもの。光を出さない物体では 0。自分の光は遮らない。</summary>
    public int Source;
    /// <summary>曲がった時空での、物体の動き（Kerr–Schild 座標の4元速度。時間を逆にし、ブラックホールの軸で表す）。FlowTime が 0 なら、止まっているとみなす。</summary>
    public Float3 Flow;
    public float FlowTime;
    /// <summary>Since から Until までの間の、Flow、FlowTime、Speed の変わり方。短い直線に分けた動きの間で、色が飛ばないようにする。</summary>
    public Float3 FlowTurn, SpeedTurn;
    public float FlowTimeTurn;

    /// <summary>光が目に届くまでに length だけ進む時の、Since と Until の真ん中からの離れ方（−0.5〜0.5）。</summary>
    public readonly float Share(float length) => Until > Since && Until < 1e30f ? XMath.Clamp((length - Since) / (Until - Since), 0f, 1f) - 0.5f : 0f;

    /// <summary>光が目に届くまでに length だけ進む時に、別の動きをしていたか。</summary>
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
    public readonly bool IsUnseen(float length) => Until != 0f && (length < Since || length >= Until);

    /// <summary>start から見えるまでに光が length だけ進む時の、光線の始点。</summary>
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
    public readonly Float3 From(Float3 start, float length) => T + ToLocal(start) + Drift * length;

    /// <summary>周りが映る面か。光速に近い物体は、映り込みを描かない。</summary>
    public readonly bool Mirrors => Finish != SurfaceFinish.Matte && Gamma == 0f;

    /// <summary>不透明な面の法線との余弦が cos の向きで来た光のうち、鏡のように返る割合。赤・緑・青の順。</summary>
    /// <remarks>金属は、色を正面の反射率とする Schlick の近似。つやは、表の塗膜のフレネルの式。</remarks>
    public readonly Float3 Mirrored(float cos)
    {
        if (!Mirrors)
            return new(0f, 0f, 0f);
        cos = XMath.Clamp(cos, 0f, 1f);
        if (Finish == SurfaceFinish.Glossy)
        {
            var share = Optics.Reflectance(cos, 1f, Coat);
            return new(share, share, share);
        }
        var rest = 1f - cos;
        var edge = rest * rest * rest * rest * rest;
        return Color + (new Float3(1f, 1f, 1f) - Color) * edge;
    }

    /// <summary>物体の中を length だけ進んだ後に残る光の割合。</summary>
    public readonly Float3 Remaining(float length) => new(XMath.Exp(-Absorption.X * length), XMath.Exp(-Absorption.Y * length), XMath.Exp(-Absorption.Z * length));

    /// <summary>
    /// start から direction（長さ1）へ進む光線が、物体を囲む球に届かないか。交点の計算を省くためのもので、当たる光線を外れとはしない。
    /// 許容値は、球の大きさの 1% と、遠い物体で距離の計算に出る FP32 の丸め誤差の分。
    /// </summary>
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
    public readonly bool IsMissedBy(Float3 start, Float3 direction)
    {
        var to = Center - start;
        var along = Float3.Dot(to, direction);
        var far = to.LengthSquared();
        var limit = ReachSquared * 1.01f + (far + start.LengthSquared()) * 1e-6f;
        return far > limit && (along < 0f || far - along * along > limit);
    }

    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
    public readonly Float3 ToLocal(Float3 d) => new(Float3.Dot(R0, d), Float3.Dot(R1, d), Float3.Dot(R2, d));
    /// <summary>単位形状の座標の法線をワールド座標へ直す（正規化しない）。</summary>
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
    public readonly Float3 NormalToWorld(Float3 n) => R0 * n.X + R1 * n.Y + R2 * n.Z;
}

/// <summary>深さ優先順に並ぶ BVH の節。外れたら Skip へ進むため、スタックが要らない。</summary>
public struct BvhNode
{
    public Float3 Min, Max;
    public int Skip, FirstTriangle, TriangleCount;
}

public struct TriangleData
{
    public Float3 A, E1, E2;
    /// <summary>角ごとの法線。滑らかな面に使う。平らな面では 0。</summary>
    public Float3 NormalA, NormalB, NormalC;

    /// <summary>球の集まりでは、A に中心、E1.X に半径を入れて使う。</summary>
    public static TriangleData Ball(Float3 center, float radius) => new() { A = center, E1 = new(radius, 0f, 0f) };
}

public struct Hit
{
    public float T;
    public Float3 Normal;
    /// <summary>明るさの計算に使う、滑らかにつないだ法線。無ければ 0 で、Normal を使う。</summary>
    public Float3 Smooth;
}

/// <summary>光線と単位形状の交差。カーネルと CPU のどちらからも呼べる。</summary>
public static class Intersection
{
    public const float Miss = float.PositiveInfinity;

    /// <summary>カメラから出る光線（始点は原点）と物体の最も近い交点。法線はワールド座標で、長さは1でない。</summary>
    /// <param name="limit">これより遠い交点は要らない。メッシュでは調べずに飛ばすので、外れとして返すことがある。</param>
    /// <param name="any">limit までのどこかに当たるかだけを知りたい時は true。最も近い交点を探さずに終える。</param>
    public static Hit Intersect(in ShapeData shape, Float3 direction, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, float limit = Miss, bool any = false) =>
        Intersect(in shape, shape.T, shape.Drift, direction, nodes, triangles, limit, any);

    /// <summary>光線の始点 from と、時刻のずれによる動き drift（どちらも単位形状の座標）を別に渡す。大きな <see cref="ShapeData"/> を写さずに調べる。</summary>
    public static Hit Intersect(in ShapeData shape, Float3 from, Float3 drift, Float3 direction, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, float limit = Miss, bool any = false)
    {
        var d = shape.ToLocal(direction) + drift;
        var scale = d.Length();
        d *= 1f / scale;
        // 始点を物体の中心に最も近い点へずらす。遠くの小さな物体でも桁落ちしないようにするため。
        var shift = -Float3.Dot(from, d);
        var o = from + d * shift;
        var min = -shift;
        Hit hit;
        if (shape.Kind == ShapeKind.Sphere) hit = Sphere(o, d, min);
        else if (shape.Kind == ShapeKind.Box) hit = Box(o, d, min);
        else if (shape.Kind == ShapeKind.Cylinder) hit = Cylinder(o, d, min);
        else if (shape.Kind == ShapeKind.Cone) hit = Cone(o, d, min);
        else if (shape.Kind == ShapeKind.Torus) hit = Torus(o, d, min, shape.Minor);
        else
        {
            // 丸め誤差で limit の手前の交点を落とさないよう、わずかに遠くまで調べる。
            var far = limit * scale - shift + (any || limit == Miss ? 0f : (1f + limit * scale + XMath.Abs(shift)) * 1e-5f);
            hit = Mesh(o, d, min, far, any, nodes, triangles, shape.FirstNode, shape.NodeCount, shape.Kind == ShapeKind.Balls);
        }
        if (hit.T == Miss)
            return hit;
        hit.T = (hit.T + shift) / scale;
        hit.Normal = shape.NormalToWorld(hit.Normal);
        hit.Smooth = shape.NormalToWorld(hit.Smooth);
        return hit;
    }

    private static Hit None => new() { T = Miss };

    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
    private static Hit Sphere(Float3 o, Float3 d, float min)
    {
        // o は中心に最も近い点なので、交点は ±√(1−|o|²)。
        var h = 1f - Float3.Dot(o, o);
        if (h < 0f)
            return None;
        var s = XMath.Sqrt(h);
        var t = -s > min ? -s : s;
        return t > min ? new() { T = t, Normal = o + d * t } : None;
    }

    private static Hit Box(Float3 o, Float3 d, float min)
    {
        float near = float.NegativeInfinity, far = float.PositiveInfinity;
        int nearAxis = 0, farAxis = 0;
        for (var axis = 0; axis < 3; axis++)
        {
            var oa = Axis(o, axis);
            var da = Axis(d, axis);
            if (da == 0f)
            {
                if (XMath.Abs(oa) > 1f)
                    return None;
                continue;
            }
            var inv = 1f / da;
            var t0 = (-1f - oa) * inv;
            var t1 = (1f - oa) * inv;
            if (t0 > t1) (t0, t1) = (t1, t0);
            if (t0 > near) { near = t0; nearAxis = axis; }
            if (t1 < far) { far = t1; farAxis = axis; }
        }
        if (near > far)
            return None;
        var t = near > min ? near : far;
        if (t <= min)
            return None;
        var hitAxis = near > min ? nearAxis : farAxis;
        var sign = Axis(o + d * t, hitAxis) > 0f ? 1f : -1f;
        return new() { T = t, Normal = new(hitAxis == 0 ? sign : 0f, hitAxis == 1 ? sign : 0f, hitAxis == 2 ? sign : 0f) };
    }

    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
    private static float Axis(Float3 v, int axis) => axis == 0 ? v.X : axis == 1 ? v.Y : v.Z;

    private static Hit Cylinder(Float3 o, Float3 d, float min)
    {
        var best = None;
        var a = d.X * d.X + d.Y * d.Y;
        var b = o.X * d.X + o.Y * d.Y;
        var c = o.X * o.X + o.Y * o.Y - 1f;
        var h = b * b - a * c;
        if (a > 0f && h >= 0f)
        {
            var s = XMath.Sqrt(h);
            for (var k = -1; k <= 1; k += 2)
            {
                var t = (-b + k * s) / a;
                var p = o + d * t;
                if (t > min && t < best.T && XMath.Abs(p.Z) <= 1f)
                    best = new() { T = t, Normal = new(p.X, p.Y, 0f) };
            }
        }
        best = Disc(o, d, min, 1f, best);
        return Disc(o, d, min, -1f, best);
    }

    private static Hit Cone(Float3 o, Float3 d, float min)
    {
        // 側面は x² + y² = ((1 − z) / 2)²。
        var best = None;
        var q = (1f - o.Z) * 0.5f;
        var dq = -d.Z * 0.5f;
        var a = d.X * d.X + d.Y * d.Y - dq * dq;
        var b = o.X * d.X + o.Y * d.Y - q * dq;
        var c = o.X * o.X + o.Y * o.Y - q * q;
        var h = b * b - a * c;
        if (h >= 0f)
        {
            // a が 0 に近くても桁落ちしない2次方程式の解き方。
            var w = -(b + (b >= 0f ? 1f : -1f) * XMath.Sqrt(h));
            for (var k = 0; k < 2; k++)
            {
                var t = k == 0 ? (a != 0f ? w / a : Miss) : (w != 0f ? c / w : Miss);
                if (!(t > min && t < best.T))
                    continue;
                var p = o + d * t;
                if (XMath.Abs(p.Z) <= 1f)
                    best = new() { T = t, Normal = new(p.X, p.Y, (1f - p.Z) * 0.25f) };
            }
        }
        return Disc(o, d, min, -1f, best);
    }

    private static Hit Disc(Float3 o, Float3 d, float min, float z, Hit best)
    {
        if (d.Z == 0f)
            return best;
        var t = (z - o.Z) / d.Z;
        var p = o + d * t;
        return t > min && t < best.T && p.X * p.X + p.Y * p.Y <= 1f
            ? new() { T = t, Normal = new(0f, 0f, z) }
            : best;
    }

    /// <summary>距離関数に沿って進む。4次方程式を FP32 で直接解くより、接線付近で安定する。</summary>
    private static Hit Torus(Float3 o, Float3 d, float min, float minor)
    {
        var bound = 1f + minor;
        var h = bound * bound - Float3.Dot(o, o);
        if (h < 0f || XMath.Sqrt(h) <= min)
            return None;
        var end = XMath.Sqrt(h);
        if (MissesRing(o, d, -end, end, minor))
            return None;
        var start = XMath.Max(-end, min);
        // 外から入る時は必ず外側。外周では境界の球と表面が接し、丸め誤差で内側と誤るため、距離の符号に頼らない。
        var side = min > -end && TorusDistance(o + d * start, minor) < 0f ? -1f : 1f;
        // 視点が表面のすぐ上にある場合も含め、刻みがこの値を切ったら表面とみなす。
        const float tolerance = 2e-6f;
        var t = start;
        for (var i = 0; i < 256; i++)
        {
            var step = side * TorusDistance(o + d * t, minor);
            if (step < tolerance)
                break;
            t += step;
            if (t > end)
                return None;
        }
        // 刻みを使い切るのは、表面のすぐ近くをかすめ続けた時だけ。外れとすると輪郭に穴が開くため、当たりとする。
        var p = o + d * t;
        var ring = XMath.Sqrt(p.X * p.X + p.Y * p.Y);
        var k = 1f - 1f / XMath.Max(ring, 1e-12f);
        return new() { T = t, Normal = new(p.X * k, p.Y * k, p.Z) };
    }

    /// <summary>
    /// 直線 o + d t（t は low〜high）が、トーラスを囲む厚さの薄い円柱を通らないか。通らなければ、距離に沿って進むまでもなく外れる。
    /// 進む刻みの許容値より十分に大きい余白を取るので、当たる光線を外れとはしない。
    /// </summary>
    private static bool MissesRing(Float3 o, Float3 d, float low, float high, float minor)
    {
        const float margin = 0.01f;
        var thick = minor + margin;
        if (d.Z == 0f)
        {
            if (XMath.Abs(o.Z) > thick)
                return true;
        }
        else
        {
            var (a, b) = ((-thick - o.Z) / d.Z, (thick - o.Z) / d.Z);
            (low, high) = (XMath.Max(low, XMath.Min(a, b)), XMath.Min(high, XMath.Max(a, b)));
        }
        // 残った区間の中で、軸に最も近い点が、外周より外にあるか。
        var flat = d.X * d.X + d.Y * d.Y;
        var at = flat > 0f ? XMath.Clamp(-(o.X * d.X + o.Y * d.Y) / flat, low, high) : low;
        var (x, y, outer) = (o.X + d.X * at, o.Y + d.Y * at, 1f + thick);
        return low > high || x * x + y * y > outer * outer;
    }

    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
    private static float TorusDistance(Float3 p, float minor)
    {
        var q = XMath.Sqrt(p.X * p.X + p.Y * p.Y) - 1f;
        return XMath.Sqrt(q * q + p.Z * p.Z) - minor;
    }

    private static Hit Mesh(Float3 o, Float3 d, float min, float limit, bool any, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, int first, int count, bool balls)
    {
        var best = None;
        var reach = limit;
        var inv = new Float3(1f / d.X, 1f / d.Y, 1f / d.Z);
        var i = first;
        // 外れた節でも continue を使わず、1か所から次へ進む（仕様06「カーネルのループの書き方」）。
        while (i < first + count)
        {
            var node = nodes[i];
            float near = min, far = reach;
            Slab(node.Min.X, node.Max.X, o.X, inv.X, ref near, ref far);
            Slab(node.Min.Y, node.Max.Y, o.Y, inv.Y, ref near, ref far);
            Slab(node.Min.Z, node.Max.Z, o.Z, inv.Z, ref near, ref far);
            var next = node.Skip;
            if (!(near > far))
            {
                for (var k = 0; k < node.TriangleCount; k++)
                {
                    var tri = triangles[node.FirstTriangle + k];
                    if (balls)
                    {
                        // 中心に最も近い点から測り、桁落ちを防ぐ。
                        var to = tri.A - o;
                        var along = Float3.Dot(to, d);
                        var off = d * along - to;
                        var h = tri.E1.X * tri.E1.X - Float3.Dot(off, off);
                        if (h < 0f)
                            continue;
                        h = XMath.Sqrt(h);
                        var at = along - h > min ? along - h : along + h;
                        if (at > min && at < reach)
                        {
                            reach = at;
                            best = new() { T = at, Normal = off + d * (at - along) };
                        }
                        continue;
                    }
                    var p = Float3.Cross(d, tri.E2);
                    var det = Float3.Dot(tri.E1, p);
                    if (det == 0f)
                        continue;
                    var s = o - tri.A;
                    var u = Float3.Dot(s, p) / det;
                    var q = Float3.Cross(s, tri.E1);
                    var v = Float3.Dot(d, q) / det;
                    var t = Float3.Dot(tri.E2, q) / det;
                    // 隣り合う三角形の継ぎ目から向こうが見えないよう、わずかに広げる。
                    if (u >= -1e-6f && v >= -1e-6f && u + v <= 1f + 1e-6f && t > min && t < reach)
                    {
                        reach = t;
                        best = new() { T = t, Normal = Float3.Cross(tri.E1, tri.E2), Smooth = tri.NormalA * (1f - u - v) + tri.NormalB * u + tri.NormalC * v };
                    }
                }
                if (any && best.T < Miss)
                    return best;
                next = i + 1;
            }
            i = next;
        }
        return best;
    }

    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
    private static void Slab(float lo, float hi, float o, float inv, ref float near, ref float far)
    {
        var a = (lo - o) * inv;
        var b = (hi - o) * inv;
        near = XMath.Max(near, XMath.Min(a, b));
        far = XMath.Min(far, XMath.Max(a, b));
    }
}
