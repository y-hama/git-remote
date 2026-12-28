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

    /// <summary>ざらついた面に現れる、光源のハイライト。</summary>
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static Float3 Highlights(int id, Float3 start, Float3 n, Float3 v, float length, ArrayView<ShapeData> shapes, ArrayView<LightData> lights, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> table)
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
                if (shape.Rough < WideLobe)
                    continue;
                var (view, seed, near) = (AreaLight.See(l, start, table), AreaLight.Seed(start, i), Between(start, n, l, i + 1, id, shapes));
                for (var k = 0; k < l.Rays; k++)
                {
                    var ray = AreaLight.Ray(l, view, start, n, k, seed, nodes, triangles, table);
                    if (ray.Reaches != 0 && Float3.Dot(n, ray.To) > 0f)
                        light += l.Color.Times(Lobe(shape, n, v, ray.To, table)).Times(Reaching(start, ray.To, ray.Distance, length, i + 1, near, shapes, nodes, triangles)) * ray.Weight;
                }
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
        var light = Highlights(id, p + off, shade, v, length, shapes, lights, nodes, triangles, warmth);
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
