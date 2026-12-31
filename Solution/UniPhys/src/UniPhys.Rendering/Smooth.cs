using ILGPU;
using UniPhys.Compute;
using ILGPU.Algorithms;
using ILGPU.Runtime;

namespace UniPhys.Rendering;

/// <summary>画面の粗さを消す。輪郭の画素だけに光線を足すことと、少ない光線で求めた間接光のざらつきを均すこと。</summary>
public sealed partial class RayTracer
{
    /// <summary>隣の画素との色の差（0〜255）がこれより大きければ、輪郭とみなす。</summary>
    private const int EdgeContrast = 8;

    private Action<Index1D, int, CameraData, ArrayView<ShapeData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<uint>, ArrayView<int>, ArrayView<int>>? mark;
    private Action<Index1D, int, CameraData, ArrayView<ShapeData>, ArrayView<LightData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<float>, ArrayView<int>, ArrayView<uint>, ArrayView<Float3>>? supersample;
    private Action<Index1D, int, int, float, CameraData, ArrayView<Float3>, ArrayView<int>, ArrayView<float>, ArrayView<Float3>, ArrayView<Float3>, ArrayView<Float3>>? soften;
    private Action<Index1D, int, CameraData, ArrayView<float>, ArrayView<Float3>>? placed;
    private MemoryBuffer1D<int, Stride1D.Dense>? edges;

    /// <summary>これより滑らかな面（分布の幅 α）は、映り込みがほぼ鏡のようにくっきりするので、ノイズを除かない。</summary>
    private const float GrainyFrom = 0.005f;
    private MemoryBuffer1D<Float3, Stride1D.Dense>? softA, softB, places;

    /// <summary>輪郭の画素を、画素の中の8か所を通る光線との平均にする。階段状の輪郭と、細い物の途切れが無くなる。</summary>
    private void SmoothEdges(int blocks, CameraData view, ArrayView<ShapeData> shapes, ArrayView<LightData> lights, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> table)
    {
        PrepareSmoothing();
        edges ??= accelerator.Allocate1D<int>(color!.Length);
        mark!(blocks, blockSize, view, shapes, nodes, triangles, color!.View, ids!.View, edges.View);
        supersample!(blocks, blockSize, view with { GlossRays = EdgeGlossRays }, shapes, lights, nodes, triangles, table, edges.View, color.View, excess!.View);
    }

    private static void MarkBlock(Index1D block, int size, CameraData camera, ArrayView<ShapeData> shapes, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<uint> color, ArrayView<int> ids, ArrayView<int> edges)
    {
        for (var n = 0; n < size; n++)
        {
            var i = Blocks.Pixel(block, n, size, color.IntLength);
            if (i >= color.IntLength)
                break;
            var width = camera.Width;
            var x = i % width;
            // ざらついた面の中の色の差は、映り込みのばらつきなので、光線を足さない。足すと、ノイズを除く前の値が混ざる。物の輪郭には足す。
            var byColor = ids[i] < 0 || !(shapes[ids[i]].Rough >= GrainyFrom);
            edges[i] = x > 0 && Differs(i, i - 1, byColor, color, ids) || x < width - 1 && Differs(i, i + 1, byColor, color, ids)
                || i >= width && Differs(i, i - width, byColor, color, ids) || i + width < color.IntLength && Differs(i, i + width, byColor, color, ids) ? 1 : 0;
            var glints = Glints(i, camera, shapes, nodes, triangles, ids);
            if (glints > 0)
                edges[i] = 1 + glints;
        }
    }

    /// <summary>
    /// 画素に、曲がった鏡か曲がった透明な面が写っているか（平らな鏡に映っている場合も）。画素より細く明るい映りがあり、
    /// 中心や隣の画素の色だけでは見つからないので、色の差が無くても多く光線を足す。
    /// </summary>
    private static int Glints(int i, CameraData camera, ArrayView<ShapeData> shapes, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<int> ids)
    {
        var id = ids[i];
        if (id < 0)
            return 0;
        if (Curved(shapes[id]))
            return shapes[id].Index == 0f ? 2 : 1;
        if (!(shapes[id].Mirrors && shapes[id].Rough < GrainyFrom))
            return 0;
        var d = Ray(camera, i);
        var (hit, seen) = Nearest(new(0f, 0f, 0f), d, 0f, camera.PixelSize, shapes, nodes, triangles);
        if (seen != id)
            return 0;
        var (n, _) = Facing(hit, d);
        var to = Optics.Reflected(d, n, n);
        var (_, beyond) = Nearest(d * hit.T + to * (hit.T * camera.PixelSize * 0.05f), to, hit.T, camera.PixelSize, shapes, nodes, triangles);
        return beyond >= 0 && Curved(shapes[beyond]) ? shapes[beyond].Index == 0f ? 2 : 1 : 0;
    }

    private static bool Curved(ShapeData shape) =>
        shape.Kind != ShapeKind.Box && (shape.Index != 0f || shape.Mirrors && shape.Rough < GrainyFrom);

    private static bool Differs(int a, int b, bool byColor, ArrayView<uint> color, ArrayView<int> ids)
    {
        var (p, q) = (color[a], color[b]);
        return ids[a] != ids[b]
            || byColor && (XMath.Abs((int)(p & 255) - (int)(q & 255)) > EdgeContrast
            || XMath.Abs((int)(p >> 8 & 255) - (int)(q >> 8 & 255)) > EdgeContrast
            || XMath.Abs((int)(p >> 16 & 255) - (int)(q >> 16 & 255)) > EdgeContrast);
    }

    private const int MostSubpixels = 32;

    private static float Frac(float v) => v - (int)v;

    private static void SupersampleBlock(Index1D block, int size, CameraData camera, ArrayView<ShapeData> shapes, ArrayView<LightData> lights,
        ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> warmth, ArrayView<int> edges, ArrayView<uint> color, ArrayView<Float3> excess)
    {
        for (var n = 0; n < size; n++)
        {
            var i = Blocks.Pixel(block, n, size, color.IntLength);
            if (i >= color.IntLength)
                break;
            if (edges[i] == 0)
                continue;
            var sum = Held(color[i], excess[i]);
            var (x, y) = camera.Center(i);
            // 画面の値の明るさ（階調の曲線の前）の最小と最大。
            var (low, high, count) = (Tone(sum), Tone(sum), edges[i] == 3 ? MostSubpixels : edges[i] == 2 ? MostSubpixels / 2 : 8);
            for (var k = 0; k < count; k++)
            {
                // 9か所目からは、画素の中にむらなく並ぶ列を使う。
                var (ex, ey) = k < 8 ? (0f, 0f) : (Frac(0.5f + 0.7548777f * (k - 7)) - 0.5f, Frac(0.5f + 0.5698403f * (k - 7)) - 0.5f);
                // 縦にも横にも重ならない8か所。
                var dx = k == 0 ? -5 : k == 1 ? 7 : k == 2 ? -7 : k == 3 ? 5 : k == 4 ? 1 : k == 5 ? -1 : k == 6 ? -3 : 3;
                var dy = k == 0 ? -7 : k == 1 ? -5 : k == 2 ? 5 : k == 3 ? 7 : k == 4 ? -3 : k == 5 ? 3 : k == 6 ? -1 : 1;
                var d = k < 8 ? camera.Direction(x + dx / 16f, y + dy / 16f) : camera.Direction(x + ex, y + ey);
                var (best, id) = Nearest(new(0f, 0f, 0f), d, 0f, camera.PixelSize, shapes, nodes, triangles);
                var seen = Seen(d, best, id, camera, shapes, lights, nodes, triangles, warmth);
                // カメラの素子が光を集めるのと同じく、光の量のまま平均してから、階調の曲線を通す。
                sum += seen;
                low = XMath.Min(low, Tone(seen));
                high = XMath.Max(high, Tone(seen));
                // 初めの4か所がほとんど同じ明るさなら、残りは足しても変わらないので、そこでやめる。
                if (k == 3 && count == 8 && high - low < 0.03f)
                    count = 4;
            }
            sum *= 1f / (count + 1);
            Keep(i, sum, color, excess);
        }
    }

    private void LoadSoftenKernels()
    {
        soften ??= accelerator.LoadKernel<int, int, float, CameraData, ArrayView<Float3>, ArrayView<int>, ArrayView<float>, ArrayView<Float3>, ArrayView<Float3>, ArrayView<Float3>>(SoftenBlock);
        placed ??= accelerator.LoadKernel<int, CameraData, ArrayView<float>, ArrayView<Float3>>(PlaceBlock);
    }

    /// <summary>間接光の平均 bounced を、同じ面の近くの画素と均す。面の境目と、物の境目は越えない。</summary>
    /// <param name="passes">均す回数。1回ごとに、届く範囲が倍になる。</param>
    private ArrayView<Float3> Soften(int blocks, CameraData view, ArrayView<Float3> light, float weight, int passes)
    {
        LoadSoftenKernels();
        softA ??= accelerator.Allocate1D<Float3>(color!.Length);
        softB ??= accelerator.Allocate1D<Float3>(color!.Length);
        // 画素に見えている点の位置。均す時に何度も使うので、先に1回だけ求める。
        places ??= accelerator.Allocate1D<Float3>(color!.Length);
        placed!(blocks, blockSize, view, depth!.View, places.View);
        var from = light;
        for (var pass = 0; pass < passes; pass++)
        {
            var to = pass % 2 == 0 ? softA.View : softB.View;
            soften!(blocks, blockSize, 1 << pass, pass == 0 ? weight : 1f, view, from, ids!.View, depth!.View, normal!.View, places.View, to);
            from = to;
        }
        return from;
    }

    private static void PlaceBlock(Index1D block, int size, CameraData camera, ArrayView<float> depth, ArrayView<Float3> places)
    {
        var end = XMath.Min((block + 1) * size, places.IntLength);
        for (var i = block * size; i < end; i++)
        {
            var (x, y) = camera.Center(i);
            places[i] = camera.Direction(x, y) * depth[i];
        }
    }

    private static void SoftenBlock(Index1D block, int size, int step, float weight, CameraData camera, ArrayView<Float3> from, ArrayView<int> ids, ArrayView<float> depth, ArrayView<Float3> normal, ArrayView<Float3> places, ArrayView<Float3> to)
    {
        var (width, count) = (camera.Width, from.IntLength);
        var end = XMath.Min((block + 1) * size, count);
        for (var i = block * size; i < end; i++)
        {
            var id = ids[i];
            if (id < 0)
            {
                to[i] = from[i] * weight;
                continue;
            }
            var (n, point) = (normal[i], places[i]);
            var (sum, total) = (new Float3(0f, 0f, 0f), 0f);
            for (var row = -2; row <= 2; row++)
                for (var column = -2; column <= 2; column++)
                {
                    var (u, j) = (i % width + column * step, i + (row * width + column) * step);
                    if (u < 0 || u >= width || j < 0 || j >= count || ids[j] != id)
                        continue;
                    var facing = XMath.Max(0f, Float3.Dot(n, normal[j]));
                    var off = XMath.Abs(Float3.Dot(n, places[j] - point));
                    if (off > 0.01f * depth[i])
                        continue;
                    var near = (row == 0 ? 0.375f : row * row == 1 ? 0.25f : 0.0625f) * (column == 0 ? 0.375f : column * column == 1 ? 0.25f : 0.0625f);
                    // 32 乗。指数と対数を使う Pow より、掛け算5回の方が速い。
                    var two = facing * facing;
                    var four = two * two;
                    var eight = four * four;
                    var sixteen = eight * eight;
                    var share = near * (sixteen * sixteen);
                    sum += from[j] * share;
                    total += share;
                }
            to[i] = total > 0f ? sum * (weight / total) : from[i] * weight;
        }
    }
}
