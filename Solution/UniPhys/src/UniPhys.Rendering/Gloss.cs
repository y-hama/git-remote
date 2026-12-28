using System.Runtime.CompilerServices;
using ILGPU;
using ILGPU.Algorithms;

namespace UniPhys.Rendering;

/// <summary>ざらついた映る面。細かい鏡が、ばらばらの向きに集まったものとして扱う（GGX の分布と Smith の隠れ方）。</summary>
/// <remarks>
/// 点と平行光の光源のハイライトは、式から直接求める。ざらつきは出ない。周りの映り込みは、面の向きの分布から選んだ光線を追って平均する。
/// 面の光源は、粗い面では光源へ飛ばす光線で、滑らかな面では映り込みの光線で求める。両方では数えない。
/// </remarks>
public sealed partial class RayTracer
{
    /// <summary>最初に見えるざらついた面から飛ばす、映り込みの光線の数。</summary>
    private const int GlossRaysFirst = 8;

    /// <summary>同じ画素を何度も求めて平均する時（止まっている画面に足す光線と、輪郭の画素）の、映り込みの光線の数。</summary>
    private const int RefineGlossRays = 8, EdgeGlossRays = 8;

    /// <summary>映り込みの先の面から、1つの光る面へ飛ばす光線の数の上限。何本もの映り込みを平均するので、少なくてよい。</summary>
    private const int GlossLightRays = 4;

    /// <summary>反射の明るさの表の、向き（傾きの余弦）と粗さ（α の平方根）の区切りの数。</summary>
    private const int AlbedoSteps = 32;

    /// <summary>
    /// 反射の割合が 1 の細かい鏡の面が、1回の反射で返す光の割合。残りは、細かい鏡の間で2回以上反射して出る分で、この表から補う。
    /// 始めの番号は、向きが i、粗さが j の値が j × <see cref="AlbedoSteps"/> + i。
    /// </summary>
    public static readonly Lazy<float[]> Albedo = new(() =>
    {
        var table = new float[AlbedoSteps * AlbedoSteps];
        Parallel.For(0, table.Length, at =>
        {
            var cos = Math.Max(at % AlbedoSteps / (AlbedoSteps - 1.0), 0.01);
            var root = at / AlbedoSteps / (AlbedoSteps - 1.0);
            var rough = Math.Max(root * root, 0.002);
            var shape = new ShapeData { Finish = SurfaceFinish.Metal, Color = new(1f, 1f, 1f), Rough = (float)rough };
            var v = new Float3((float)Math.Sqrt(1 - cos * cos), 0f, (float)cos);
            const int across = 64;
            var sum = 0.0;
            for (var i = 0; i < across * across; i++)
                sum += Sampled(shape, new(0f, 0f, 1f), v, (i % across + 0.5f) / across, (i / across + 0.5f) / across).Share.X;
            table[at] = (float)Math.Clamp(sum / (across * across), 0.05, 1);
        });
        return table;
    });

    /// <summary>細かい鏡の間で何度も反射して出る光の分だけ、1回の反射の明るさを強める倍率（Turquin 2019）。赤・緑・青の順。</summary>
    private static Float3 Restored(ShapeData shape, float cos, ArrayView<float> table)
    {
        var x = XMath.Clamp(cos, 0f, 1f) * (AlbedoSteps - 1);
        var y = XMath.Clamp(XMath.Sqrt(shape.Rough), 0f, 1f) * (AlbedoSteps - 1);
        var (i, j) = (XMath.Min((int)x, AlbedoSteps - 2), XMath.Min((int)y, AlbedoSteps - 2));
        var (a, b) = (x - i, y - j);
        var first = shape.AlbedoFirst + j * AlbedoSteps + i;
        var once = (table[first] * (1f - a) + table[first + 1] * a) * (1f - b) + (table[first + AlbedoSteps] * (1f - a) + table[first + AlbedoSteps + 1] * a) * b;
        return new Float3(1f, 1f, 1f) + shape.Mirrored(1f) * ((1f - once) / once);
    }

    /// <summary>映り込みの光線が当たっても、光る色を足さない光源。</summary>
    /// <summary>面の光源のハイライトで、光源へ向ける光線1本あたりの、反射の向きの光線の数。</summary>
    /// <remarks>
    /// 滑らかな面では、反射の向きが光源の一部にだけ重なる縁で、当たった画素だけが白くなるので、多く選ぶ。粗い面は光源へ向ける光線が主になり、
    /// 増やしても変わらない。足して平均する画像では、平均がばらつきを減らすので、増やさない。
    /// </remarks>
    private static int Extra(CameraData camera, float rough) => camera.GlossSample > 0 || rough >= WideLobe ? 1 : 8;

    /// <summary>映り込みの先の面で、面の光源のハイライトを光源へ向ける光線でも求める粗さ（分布の幅）の下限。これより滑らかな面は、反射の向きの光線が当たった時に足す。</summary>
    private const float WideLobe = 0.04f;

    private const int ShowLamps = 0, HideAll = 1, HideArea = 2;

    /// <summary><see cref="HideAll"/> と同じく隠すが、平らな鏡に映る光源はハイライトに数えていない。映り込みの先のざらついた面。</summary>
    private const int HideDirect = 3, HidePoints = 4;

    private static int Hidden(float rough) => rough > 0f ? HideAll : ShowLamps;

    /// <summary>物体 id の面の光る色を、すでに別の方法で数えたか。</summary>
    private static bool Counted(int id, int hide, ArrayView<ShapeData> shapes, ArrayView<LightData> lights)
    {
        var source = shapes[id].Source - 1;
        return hide != ShowLamps && source >= 0 && (hide == HideArea ? lights[source].Kind == LightKind.Area
            : hide != HidePoints || lights[source].Kind != LightKind.Area);
    }

    /// <summary>傾きの余弦が cos の向きから、ほかの細かい鏡に隠れずに見える割合（Smith、GGX）。</summary>
    private static float Seen(float cos, float rough) => 2f * cos / (cos + XMath.Sqrt(rough * rough + (1f - rough * rough) * cos * cos));

    /// <summary>法線 n、光線の来た向きの逆 v の面で、(u, w) で選んだ細かい鏡による反射の向きと、そこで返る光の割合。</summary>
    /// <remarks>細かい鏡の間で何度も反射する分を含む。面の下へ向かう時は、割合を 0 にする。</remarks>
    public static (Float3 To, Float3 Share) Scattered(ShapeData shape, Float3 n, Float3 v, float u, float w, ArrayView<float> table)
    {
        var (to, share) = Sampled(shape, n, v, u, w);
        return (to, share.Times(Restored(shape, Float3.Dot(n, v), table)));
    }

    /// <summary>1回の反射だけの <see cref="Scattered"/>。</summary>
    /// <remarks>v から見える細かい鏡の向きを、見える広さの割合で選ぶ（Heitz 2018）。</remarks>
    private static (Float3 To, Float3 Share) Sampled(ShapeData shape, Float3 n, Float3 v, float u, float w)
    {
        var rough = shape.Rough;
        var (a, b) = (AreaLight.Turned(n, 1f, 0f, 0f), AreaLight.Turned(n, 0f, 1f, 0f));
        var seen = new Float3(rough * Float3.Dot(v, a), rough * Float3.Dot(v, b), XMath.Max(Float3.Dot(v, n), 1e-4f)).Normalized();
        var flat = seen.X * seen.X + seen.Y * seen.Y;
        var t1 = flat > 0f ? new Float3(-seen.Y, seen.X, 0f) * (1f / XMath.Sqrt(flat)) : new Float3(1f, 0f, 0f);
        var t2 = Float3.Cross(seen, t1);
        var (wide, turn) = (XMath.Sqrt(u), 2f * XMath.PI * w);
        var (x, y) = (wide * XMath.Cos(turn), wide * XMath.Sin(turn));
        var half = 0.5f * (1f + seen.Z);
        y = (1f - half) * XMath.Sqrt(XMath.Max(0f, 1f - x * x)) + half * y;
        var m = t1 * x + t2 * y + seen * XMath.Sqrt(XMath.Max(0f, 1f - x * x - y * y));
        var h = new Float3(rough * m.X, rough * m.Y, XMath.Max(1e-6f, m.Z)).Normalized();
        var facet = a * h.X + b * h.Y + n * h.Z;
        var along = Float3.Dot(v, facet);
        var to = (facet * (2f * along) - v).Normalized();
        var up = Float3.Dot(to, n);
        return (to, up > 0f ? shape.Mirrored(along) * Seen(up, rough) : new Float3(0f, 0f, 0f));
    }

    /// <summary>光源の向き to からの光が、ざらついた面で v の向きへ返る割合。面の傾きの余弦と π を掛けた値で、拡散の明るさと同じ単位。</summary>
    private static Float3 Lobe(ShapeData shape, Float3 n, Float3 v, Float3 to, ArrayView<float> table)
    {
        var (up, view) = (Float3.Dot(n, to), XMath.Max(Float3.Dot(n, v), 1e-4f));
        if (!(up > 0f))
            return new(0f, 0f, 0f);
        var h = (to + v).Normalized();
        var rough = shape.Rough;
        var (tilt, cos) = (Float3.Cross(n, h).LengthSquared(), Float3.Dot(n, h));
        // 分布の式は、滑らかな面の正面で桁落ちしないように、傾きの正弦で書く。
        var k = rough / (tilt + cos * cos * rough * rough);
        return shape.Mirrored(Float3.Dot(v, h)).Times(Restored(shape, view, table)) * (k * k * Seen(view, rough) * Seen(up, rough) / (4f * view));
    }

    /// <summary>ざらついた面の v の向きに、長さ1の向き to へ映り込みの光線が選ばれる確率の密度（<see cref="Sampled"/>）。</summary>
    private static float Picked(ShapeData shape, Float3 n, Float3 v, Float3 to)
    {
        var view = XMath.Max(Float3.Dot(n, v), 1e-4f);
        var h = (to + v).Normalized();
        var rough = shape.Rough;
        var cos = Float3.Dot(n, h);
        var tilt = Float3.Cross(n, h).LengthSquared();
        var k = rough / (tilt + cos * cos * rough * rough);
        return k * k * Seen(view, rough) / (4f * XMath.PI * view);
    }

    /// <summary>光源を映して光線を向けられる鏡。止まっている、粗さの無い直方体の面。曲がった鏡は、反射の向きの光線が偶然届くことに任せる。</summary>
    private static bool IsPlaneMirror(in ShapeData shape) =>
        shape.Kind == ShapeKind.Box && shape.IsGuide == 0 && shape.Index == 0f && shape.Mirrors && shape.Rough == 0f && shape.Gamma == 0f && shape.Until == 0f;

    /// <summary>鏡の直方体の面のうち、start と光源の位置 lamp の両方が表側にあるもの。光源が映りうる面は、多くても1つ考えれば足りる。</summary>
    private static bool Mirrorward(in ShapeData shape, Float3 start, Float3 lamp, out Float3 normal, out Float3 at)
    {
        var from = start - shape.Center;
        var to = lamp - shape.Center;
        for (var axis = 0; axis < 3; axis++)
        {
            var row = axis == 0 ? shape.R0 : axis == 1 ? shape.R1 : shape.R2;
            var half = 1f / row.Length();
            var across = row * half;
            var along = Float3.Dot(from, across);
            var side = along > 0f ? 1f : -1f;
            if (along * side > half && Float3.Dot(to, across) * side > half)
            {
                normal = across * side;
                at = shape.Center + normal * half;
                return true;
            }
        }
        (normal, at) = (default, default);
        return false;
    }

    /// <summary>点 at を通り normal を法線とする鏡に映った光源。</summary>
    private static LightData Reflect(LightData l, Float3 at, Float3 normal)
    {
        l.Vector -= normal * (2f * Float3.Dot(l.Vector - at, normal));
        l.AxisX -= normal * (2f * Float3.Dot(l.AxisX, normal));
        l.AxisY -= normal * (2f * Float3.Dot(l.AxisY, normal));
        l.AxisZ -= normal * (2f * Float3.Dot(l.AxisZ, normal));
        return l;
    }

    /// <summary>正弦が sin の角。CUDA の Asin は遅いので、多項式に置き換えた Acos で求める（D-291）。</summary>
    private static float Spans(float sin) => XMath.Acos(XMath.Sqrt(XMath.Max(0f, 1f - XMath.Min(1f, sin * sin))));

    /// <summary>反射の向きの光線の数が、光源へ向ける光線の何倍要るか。</summary>
    /// <param name="mirrored">粗さが 0 の時の反射の向き。</param>
    /// <remarks>
    /// 反射の向きの広がり（α の数倍）が光源にかからない所では 0（光源へ向ける光線だけで、ばらつきが小さい）、光源の内側に収まる所では 1、
    /// 光源の縁にかかる所だけ extra とする。本数は点と光源の位置だけで決まり、光線の当たり方によらないので、どの本数でも偏りは無い。
    /// </remarks>
    private static int MirrorShare(LightData l, Float3 start, Float3 mirrored, float rough, int extra)
    {
        var to = l.Vector - start;
        var distance = to.Length();
        var lamp = Spans(l.Reach / distance);
        var apart = XMath.Acos(XMath.Clamp(Float3.Dot(mirrored, to) / distance, -1f, 1f));
        var spread = 6f * rough;
        return apart > lamp + spread ? 0 : apart + spread < lamp ? 1 : extra;
    }

    /// <summary>鏡の向こうの光源 image が、start から鏡 shape を通して見えうるか。見えなければ、どちらの光線も届かないので調べない。</summary>
    private static bool Appears(in ShapeData shape, Float3 start, LightData image)
    {
        var (window, lamp) = (shape.Center - start, image.Vector - start);
        var (near, far) = (window.Length(), lamp.Length());
        var (size, reach) = (XMath.Sqrt(shape.ReachSquared), image.Reach);
        if (!(near > size) || !(far > reach))
            return true;
        return XMath.Acos(XMath.Clamp(Float3.Dot(window, lamp) / (near * far), -1f, 1f)) <= Spans(size / near) + Spans(reach / far);
    }

    /// <summary>start から to の向きへ distance 進むまでに、透明な物体があるか。</summary>
    /// <remarks>
    /// 透明な物体を通る光は曲がるので、光源へまっすぐ向ける光線では求められない。そういう向きはハイライトに数えず、
    /// 屈折を追う反射の向きの光線（<see cref="Follow"/>）に任せる。
    /// </remarks>
    private static bool Veiling(ulong near, Float3 start, Float3 to, float distance, float length, ArrayView<ShapeData> shapes, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles)
    {
        for (var i = 0; i < shapes.IntLength; i++)
        {
            // near は、start と光源の間に入りうる物体（<see cref="Between"/>）。
            if (i < 64 && (near >> i & 1ul) == 0ul)
                continue;
            ref var shape = ref shapes[i];
            if (shape.Index == 0f || shape.IsGuide != 0 || shape.IsMissedBy(start, to))
                continue;
            if (Intersection.Intersect(in shape, shape.From(start, length), shape.Drift, to, nodes, triangles, distance, any: shape.Until == 0f).T < distance)
                return true;
        }
        return false;
    }

    /// <summary>
    /// start から to の向きへ distance 先の光源まで、届く光の割合。mirror が 0 以上なら、その鏡で1回反射してから届く道を調べる
    /// （光源は鏡の向こうに映した位置にある）。初めに鏡に当たらない向きは 0。
    /// </summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static Float3 Arriving(int mirror, int source, ulong near, Float3 start, Float3 to, float distance, float length, ArrayView<ShapeData> shapes, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles)
    {
        if (mirror < 0)
            return Veiling(near, start, to, distance, length, shapes, nodes, triangles) ? new(0f, 0f, 0f) : Reaching(start, to, distance, length, source, near, shapes, nodes, triangles);
        ref var face = ref shapes[mirror];
        var hit = Intersection.Intersect(in face, face.From(start, length), face.Drift, to, nodes, triangles, distance);
        if (!(hit.T < distance))
            return new(0f, 0f, 0f);
        var normal = hit.Normal.Normalized();
        if (!(Float3.Dot(normal, to) < 0f))
            return new(0f, 0f, 0f);
        var p = start + to * hit.T;
        var on = Optics.Reflected(to, normal, normal);
        var off = p + normal * (hit.T * 1e-4f + 1e-6f);
        if (Veiling(ulong.MaxValue, start, to, hit.T, length, shapes, nodes, triangles) || Veiling(ulong.MaxValue, off, on, distance - hit.T, length + hit.T, shapes, nodes, triangles))
            return new(0f, 0f, 0f);
        var left = face.Mirrored(-Float3.Dot(normal, to));
        return left.Times(Reaching(start, to, hit.T * (1f - 1e-4f), length, source, ulong.MaxValue, shapes, nodes, triangles))
            .Times(Reaching(off, on, distance - hit.T, length + hit.T, source, ulong.MaxValue, shapes, nodes, triangles));
    }

    /// <summary>ざらついた面に現れる、面の光源 l のハイライト。色は掛けていない。</summary>
    /// <remarks>
    /// 光源の上の点へ向ける光線と、面の反射の向きに選ぶ光線の両方を使う（多重重点サンプリング、Veach 1997）。光源が大きくて面が滑らかな時は
    /// 反射の向きの光線が、光源が小さくて面が粗い時は光源へ向ける光線が、ばらつきの少ない値を出す。向きごとに、その向きを選びやすい方を
    /// 重くして合わせる。2つの重みの和はどの向きでも 1 なので、偏りは無い。重みに使う光源側の密度は、光源を囲む球の見える広さから決める
    /// 目安でよい（両方の光線が同じ値を使えば、重みの和は 1 のまま）。
    /// </remarks>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static Float3 Gleam(int extra, int mirror, int id, int index, LightData l, ShapeData shape, Float3 start, Float3 n, Float3 v, float length, ArrayView<ShapeData> shapes, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> table)
    {
        var light = new Float3(0f, 0f, 0f);
        var times = MirrorShare(l, start, n * (2f * Float3.Dot(n, v)) - v, shape.Rough, extra);
        // 反射の向きの広がりがかからない光源は、裾の弱い光だけなので、光源へ向ける光線も少なくてよい。
        if (times == 0)
            l.Rays = XMath.Max(1, l.Rays / 4);
        var (view, seed, near) = (AreaLight.See(l, start, table), AreaLight.Seed(start, index), Between(start, n, l, index + 1, id, shapes));
        var lamp = l.AsShape(start);
        var wanted = l.Rays * (l.Vector - start).LengthSquared() / (XMath.PI * l.Reach * l.Reach);
        // 反射の向きの光線は、光る面に当たらなければ交点を1回調べるだけで済むので、多く選ぶ。滑らかな面の映り込みの縁で、
        // 当たった画素だけが白くなる粒を抑える。
        var mirrors = l.Rays * times;
        for (var k = 0; k < XMath.Max(l.Rays, mirrors); k++)
        {
            var ray = k < l.Rays ? AreaLight.Ray(l, view, start, n, k, seed, nodes, triangles, table) : default;
            if (ray.Reaches != 0 && Float3.Dot(n, ray.To) > 0f)
            {
                var weight = wanted / (wanted + mirrors * Picked(shape, n, v, ray.To));
                light += Lobe(shape, n, v, ray.To, table).Times(Arriving(mirror, index + 1, near, start, ray.To, ray.Distance, length, shapes, nodes, triangles)) * (ray.Weight * weight);
            }
            var (a, b) = AreaLight.Spread(k, AreaLight.Mixed(seed + 0x3C6EF372u));
            var (to, share) = Scattered(shape, n, v, a, b, table);
            if (k >= mirrors || !(share.X + share.Y + share.Z > 0f))
                continue;
            var at = Intersection.Intersect(in lamp, to, nodes, triangles).T;
            if (!(at < Intersection.Miss))
                continue;
            var picked = mirrors * Picked(shape, n, v, to);
            light += share.Times(Arriving(mirror, index + 1, near, start, to, at, length, shapes, nodes, triangles)) * (l.Radiance * XMath.PI * picked / (wanted + picked) / mirrors);
        }
        return light;
    }

    /// <summary>ざらついた面に現れる、光源のハイライト。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static Float3 Highlights(bool mirrored, bool area, int extra, int id, Float3 start, Float3 n, Float3 v, float length, ArrayView<ShapeData> shapes, ArrayView<LightData> lights, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> table)
    {
        var shape = shapes[id];
        var light = new Float3(0f, 0f, 0f);
        for (var i = 0; i < lights.IntLength; i++)
        {
            var l = lights[i];
            if (l.Kind is LightKind.Ambient or LightKind.Sky or LightKind.Room || shape.Source == i + 1)
                continue;
            if (l.Kind == LightKind.Area)
            {
                if (!area)
                    continue;
                light += l.Color.Times(Gleam(extra, -1, id, i, l, shape, start, n, v, length, shapes, nodes, triangles, table));
                // 平らな鏡に映った光源も、鏡の向こうに置いた光源として、同じように光線を向ける。
                for (var m = 0; mirrored && m < shapes.IntLength; m++)
                    if (IsPlaneMirror(shapes[m]) && Mirrorward(shapes[m], start, l.Vector, out var normal, out var at) && Appears(shapes[m], start, Reflect(l, at, normal)))
                        light += l.Color.Times(Gleam(extra, m, id, i, Reflect(l, at, normal), shape, start, n, v, length, shapes, nodes, triangles, table));
                continue;
            }
            var to = l.Kind == LightKind.Directional ? l.Vector : l.Vector - start;
            var distance = l.Kind == LightKind.Directional ? Intersection.Miss : to.Length();
            to = to.Normalized();
            if (Float3.Dot(n, to) > 0f)
                light += l.Color.Times(Lobe(shape, n, v, to, table)).Times(Reaching(start, to, distance, length, i + 1, ulong.MaxValue, shapes, nodes, triangles))
                    * (l.Kind == LightKind.Directional ? 1f : l.RangeSquared / (distance * distance));
        }
        return light;
    }

    /// <summary>カメラから最初に見えるざらついた面の光の量。映り込みは、何本かの光線の平均にする。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static Float3 Blurred(int id, Float3 p, Float3 n, Float3 shade, Float3 d, float length, float arriving, CameraData camera, ArrayView<ShapeData> shapes, ArrayView<LightData> lights, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> warmth)
    {
        var shape = shapes[id];
        var v = d * -1f;
        var off = n * (length * camera.PixelSize * 0.5f);
        var light = Highlights(true, true, Extra(camera, shape.Rough), id, p + off, shade, v, length, shapes, lights, nodes, triangles, warmth);
        if (shape.Finish != SurfaceFinish.Metal)
            light += (new Float3(1f, 1f, 1f) - shape.Mirrored(Float3.Dot(shade, v))).Times(Shade(id, p, off, shade, d, length, arriving, int.MaxValue, shapes, lights, nodes, triangles, warmth));
        // 映り込みを別に求める時は、ここでは足さない（<see cref="DenoiseGloss"/>）。
        return camera.GlossRays == SeparateReflections ? light : light + Mirrored(shape, p, n, shade, v, length, arriving, camera, shapes, lights, nodes, triangles, warmth).Mean;
    }

    /// <summary>ざらついた面に映る光の量の平均と、その平均の確かでなさ（光の量の平方根で表した明るさの分散 ÷ 光線の数）。</summary>
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
    private static (Float3 Mean, float Variance) Mirrored(ShapeData shape, Float3 p, Float3 n, Float3 shade, Float3 v, float length, float arriving, CameraData camera, ArrayView<ShapeData> shapes, ArrayView<LightData> lights, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> warmth)
    {
        // 乱数は、光が当たる点の座標から決める。視点と物が動かなければ、ざらつきはちらつかない。
        // 後で足す画像では、画素ごとに1つの点の列の続きを使う。枚ごとに選び直すより、重なりと隙間が少なく、平均が早く落ち着く。
        var seed = camera.GlossSample > 0 ? camera.GlossSeed : AreaLight.Seed(p, 97);
        var mirrored = new Float3(0f, 0f, 0f);
        // 明るさのばらつきを見て本数を増やすと、明るい物に当たらなかった画素が少ない本数で終わり、映り込みが暗い方へ偏る。本数は決めておく。
        var count = camera.GlossRays > 0 ? camera.GlossRays : GlossRaysFirst;
        var first = camera.GlossSample > 0 ? (camera.GlossSample - 1) * count : 0;
        var (tones, squares) = (0f, 0f);
        for (var k = 0; k < count; k++)
        {
            var (u, w) = AreaLight.Spread(first + k, seed);
            var (to, share) = Scattered(shape, shade, v, u, w, warmth);
            var found = new Float3(0f, 0f, 0f);
            if (Float3.Dot(to, n) > 0f && share.X + share.Y + share.Z > 0f)
                found = share.Times(Follow(Leave(p, to, length, camera), to, -1, length, arriving, Hidden(shape.Rough), GlossLightRays, camera, shapes, lights, nodes, triangles, warmth));
            mirrored += found;
            var bright = XMath.Sqrt(XMath.Min(0.3f * found.X + 0.6f * found.Y + 0.1f * found.Z, 1f));
            (tones, squares) = (tones + bright, squares + bright * bright);
        }
        var average = tones / count;
        return (mirrored * (1f / count), XMath.Max(0f, squares / count - average * average) / count);
    }
}
