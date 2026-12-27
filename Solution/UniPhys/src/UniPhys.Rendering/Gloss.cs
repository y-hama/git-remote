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
    private const int GlossRays = 8;

    /// <summary>面の光源のハイライトを、光源へ飛ばす光線で求める粗さ（分布の幅。「粗さ」の2乗）の下限。</summary>
    private const float WideLobe = 0.04f;

    /// <summary>映り込みの光線が当たっても、光る色を足さない光源。</summary>
    private const int ShowLamps = 0, HidePoints = 1, HideAll = 2;

    private static int Hidden(float rough) => rough >= WideLobe ? HideAll : HidePoints;

    /// <summary>物体 id の面の光る色を、すでに別の方法で数えたか。</summary>
    private static bool Counted(int id, int hide, ArrayView<ShapeData> shapes, ArrayView<LightData> lights)
    {
        var source = shapes[id].Source - 1;
        return hide != ShowLamps && source >= 0 && (hide == HideAll || lights[source].Kind != LightKind.Area);
    }

    /// <summary>傾きの余弦が cos の向きから、ほかの細かい鏡に隠れずに見える割合（Smith、GGX）。</summary>
    private static float Seen(float cos, float rough) => 2f * cos / (cos + XMath.Sqrt(rough * rough + (1f - rough * rough) * cos * cos));

    /// <summary>法線 n、光線の来た向きの逆 v の面で、(u, w) で選んだ細かい鏡による反射の向きと、そこで返る光の割合。</summary>
    /// <remarks>v から見える細かい鏡の向きを、見える広さの割合で選ぶ（Heitz 2018）。面の下へ向かう時は、割合を 0 にする。</remarks>
    internal static (Float3 To, Float3 Share) Scattered(ShapeData shape, Float3 n, Float3 v, float u, float w)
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
    private static Float3 Lobe(ShapeData shape, Float3 n, Float3 v, Float3 to)
    {
        var (up, view) = (Float3.Dot(n, to), XMath.Max(Float3.Dot(n, v), 1e-4f));
        if (!(up > 0f))
            return new(0f, 0f, 0f);
        var h = (to + v).Normalized();
        var rough = shape.Rough;
        var (tilt, cos) = (Float3.Cross(n, h).LengthSquared(), Float3.Dot(n, h));
        // 分布の式は、滑らかな面の正面で桁落ちしないように、傾きの正弦で書く。
        var k = rough / (tilt + cos * cos * rough * rough);
        return shape.Mirrored(Float3.Dot(v, h)) * (k * k * Seen(view, rough) * Seen(up, rough) / (4f * view));
    }

    /// <summary>ざらついた面に現れる、光源のハイライト。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static Float3 Highlights(int id, Float3 start, Float3 n, Float3 v, float length, ArrayView<ShapeData> shapes, ArrayView<LightData> lights, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> table)
    {
        var shape = shapes[id];
        var light = new Float3(0f, 0f, 0f);
        for (var i = 0; i < lights.IntLength; i++)
        {
            var l = lights[i];
            if (l.Kind == LightKind.Ambient || shape.Source == i + 1)
                continue;
            if (l.Kind == LightKind.Area)
            {
                if (shape.Rough < WideLobe)
                    continue;
                var (view, seed, near) = (AreaLight.See(l, start, table), AreaLight.Seed(start, i), Between(start, n, l, i + 1, id, shapes));
                for (var k = 0; k < l.Rays; k++)
                {
                    var ray = AreaLight.Ray(l, view, start, n, k, seed, nodes, triangles, table);
                    if (ray.Reaches != 0 && Float3.Dot(n, ray.To) > 0f)
                        light += l.Color.Times(Lobe(shape, n, v, ray.To)).Times(Reaching(start, ray.To, ray.Distance, length, i + 1, near, shapes, nodes, triangles)) * ray.Weight;
                }
                continue;
            }
            var to = l.Kind == LightKind.Directional ? l.Vector : l.Vector - start;
            var distance = l.Kind == LightKind.Directional ? Intersection.Miss : to.Length();
            to = to.Normalized();
            if (Float3.Dot(n, to) > 0f)
                light += l.Color.Times(Lobe(shape, n, v, to)).Times(Reaching(start, to, distance, length, i + 1, ulong.MaxValue, shapes, nodes, triangles))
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
        var light = Highlights(id, p + off, shade, v, length, shapes, lights, nodes, triangles, warmth);
        if (shape.Finish != SurfaceFinish.Metal)
            light += (new Float3(1f, 1f, 1f) - shape.Mirrored(Float3.Dot(shade, v))).Times(Shade(id, p, off, shade, d, length, arriving, shapes, lights, nodes, triangles, warmth));
        // 乱数は、光が当たる点の座標から決める。視点と物が動かなければ、ざらつきはちらつかない。
        var seed = AreaLight.Seed(p, 97);
        var mirrored = new Float3(0f, 0f, 0f);
        for (var k = 0; k < GlossRays; k++)
        {
            var (u, w) = AreaLight.Spread(k, seed);
            var (to, share) = Scattered(shape, shade, v, u, w);
            if (Float3.Dot(to, n) > 0f && share.X + share.Y + share.Z > 0f)
                mirrored += share.Times(Follow(Leave(p, to, length, camera), to, -1, length, arriving, Hidden(shape.Rough), camera, shapes, lights, nodes, triangles, warmth));
        }
        return light + mirrored * (1f / GlossRays);
    }
}
