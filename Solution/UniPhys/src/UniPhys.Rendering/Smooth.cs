using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;

namespace UniPhys.Rendering;

/// <summary>画面の粗さを消す。輪郭の画素だけに光線を足すことと、少ない光線で求めた間接光のざらつきを均すこと。</summary>
public sealed partial class RayTracer
{
    /// <summary>隣の画素との色の差（0〜255）がこれより大きければ、輪郭とみなす。</summary>
    private const int EdgeContrast = 8;

    private Action<Index1D, int, int, ArrayView<uint>, ArrayView<int>, ArrayView<int>>? mark;
    private Action<Index1D, int, CameraData, ArrayView<ShapeData>, ArrayView<LightData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<float>, ArrayView<int>, ArrayView<uint>>? supersample;
    private Action<Index1D, int, int, float, CameraData, ArrayView<Float3>, ArrayView<int>, ArrayView<float>, ArrayView<Float3>, ArrayView<Float3>>? soften;
    private MemoryBuffer1D<int, Stride1D.Dense>? edges;
    private MemoryBuffer1D<uint, Stride1D.Dense>? grain;
    private Action<Index1D, int, int, ArrayView<ShapeData>, ArrayView<int>, ArrayView<uint>, ArrayView<uint>>? despeckle;

    /// <summary>これより滑らかな面（分布の幅 α）は、映り込みがほぼ鏡のようにくっきりするので、ざらつきを除かない。</summary>
    private const float GrainyFrom = 0.005f;
    private MemoryBuffer1D<Float3, Stride1D.Dense>? softA, softB;

    /// <summary>ざらついた面に残る、周りから飛び抜けた画素を、まわりの画素の値の範囲に収める。</summary>
    /// <remarks>平均ではないので、輪郭や映り込みの境目はぼけない。止まっている画面に光線を足した画像と、保存する静止画には使わない。</remarks>
    private void Despeckle(int blocks, int width, ArrayView<ShapeData> shapes)
    {
        despeckle ??= accelerator.LoadAutoGroupedStreamKernel<Index1D, int, int, ArrayView<ShapeData>, ArrayView<int>, ArrayView<uint>, ArrayView<uint>>(DespeckleBlock);
        grain ??= accelerator.Allocate1D<uint>(color!.Length);
        color!.View.CopyTo(grain.View);
        despeckle(blocks, blockSize, width, shapes, ids!.View, grain.View, color.View);
    }

    private static void DespeckleBlock(Index1D block, int size, int width, ArrayView<ShapeData> shapes, ArrayView<int> ids, ArrayView<uint> from, ArrayView<uint> color)
    {
        for (var n = 0; n < size; n++)
        {
            var i = Blocks.Pixel(block, n, size, color.IntLength);
            if (i >= color.IntLength)
                break;
            var id = ids[i];
            var (x, rows) = (i % width, color.IntLength / width);
            if (id < 0 || !(shapes[id].Rough >= GrainyFrom) || x == 0 || x == width - 1 || i < width || i / width >= rows - 1)
                continue;
            var pixel = 0xff000000u;
            for (var shift = 0; shift < 24; shift += 8)
            {
                // まわりの8画素の、2番目に小さい値から2番目に大きい値までに収める。ほかの物体の画素は、真ん中の画素の値とする。
                var (low, next, high, second) = (255u, 255u, 0u, 0u);
                for (var a = 0; a < 9; a++)
                {
                    if (a == 4)
                        continue;
                    var one = Value(i + (a / 3 - 1) * width + a % 3 - 1, i, id, shift, ids, from);
                    (low, next) = one < low ? (one, low) : (low, XMath.Min(next, one));
                    (high, second) = one > high ? (one, high) : (high, XMath.Max(second, one));
                }
                var own = from[i] >> shift & 255u;
                pixel |= XMath.Clamp(own, next, second) << shift;
            }
            color[i] = pixel;
        }
    }

    private static uint Value(int at, int middle, int id, int shift, ArrayView<int> ids, ArrayView<uint> color) =>
        color[ids[at] == id ? at : middle] >> shift & 255u;

    /// <summary>輪郭の画素を、画素の中の8か所を通る光線との平均にする。階段状の輪郭と、細い物の途切れが無くなる。</summary>
    private void SmoothEdges(int blocks, CameraData view, ArrayView<ShapeData> shapes, ArrayView<LightData> lights, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> table)
    {
        mark ??= accelerator.LoadAutoGroupedStreamKernel<Index1D, int, int, ArrayView<uint>, ArrayView<int>, ArrayView<int>>(MarkBlock);
        supersample ??= accelerator.LoadAutoGroupedStreamKernel<Index1D, int, CameraData, ArrayView<ShapeData>, ArrayView<LightData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<float>, ArrayView<int>, ArrayView<uint>>(SupersampleBlock);
        edges ??= accelerator.Allocate1D<int>(color!.Length);
        mark(blocks, blockSize, view.Width, color!.View, ids!.View, edges.View);
        supersample(blocks, blockSize, view with { GlossRays = EdgeGlossRays }, shapes, lights, nodes, triangles, table, edges.View, color.View);
    }

    private static void MarkBlock(Index1D block, int size, int width, ArrayView<uint> color, ArrayView<int> ids, ArrayView<int> edges)
    {
        for (var n = 0; n < size; n++)
        {
            var i = Blocks.Pixel(block, n, size, color.IntLength);
            if (i >= color.IntLength)
                break;
            var x = i % width;
            edges[i] = x > 0 && Differs(i, i - 1, color, ids) || x < width - 1 && Differs(i, i + 1, color, ids)
                || i >= width && Differs(i, i - width, color, ids) || i + width < color.IntLength && Differs(i, i + width, color, ids) ? 1 : 0;
        }
    }

    private static bool Differs(int a, int b, ArrayView<uint> color, ArrayView<int> ids)
    {
        var (p, q) = (color[a], color[b]);
        return ids[a] != ids[b]
            || XMath.Abs((int)(p & 255) - (int)(q & 255)) > EdgeContrast
            || XMath.Abs((int)(p >> 8 & 255) - (int)(q >> 8 & 255)) > EdgeContrast
            || XMath.Abs((int)(p >> 16 & 255) - (int)(q >> 16 & 255)) > EdgeContrast;
    }

    private static void SupersampleBlock(Index1D block, int size, CameraData camera, ArrayView<ShapeData> shapes, ArrayView<LightData> lights,
        ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> warmth, ArrayView<int> edges, ArrayView<uint> color)
    {
        for (var n = 0; n < size; n++)
        {
            var i = Blocks.Pixel(block, n, size, color.IntLength);
            if (i >= color.IntLength)
                break;
            if (edges[i] == 0)
                continue;
            var c = color[i];
            var sum = new Float3(Linear(c & 255), Linear(c >> 8 & 255), Linear(c >> 16 & 255));
            var (x, y) = camera.Center(i);
            for (var k = 0; k < 8; k++)
            {
                // 縦にも横にも重ならない8か所。
                var dx = k == 0 ? 1 : k == 1 ? -1 : k == 2 ? 5 : k == 3 ? -3 : k == 4 ? -5 : k == 5 ? -7 : k == 6 ? 3 : 7;
                var dy = k == 0 ? -3 : k == 1 ? 3 : k == 2 ? 1 : k == 3 ? -5 : k == 4 ? 5 : k == 5 ? -1 : k == 6 ? 7 : -7;
                var d = camera.Direction(x + dx / 16f, y + dy / 16f);
                var (best, id) = Nearest(new(0f, 0f, 0f), d, 0f, camera, shapes, nodes, triangles);
                var seen = Seen(d, best, id, camera, shapes, lights, nodes, triangles, warmth);
                // 明るすぎる所は、画素にする時と同じように、切ってから平均する。
                sum += new Float3(XMath.Min(seen.X, 1f), XMath.Min(seen.Y, 1f), XMath.Min(seen.Z, 1f));
            }
            sum *= 1f / 9f;
            color[i] = Pack(new(Srgb(sum.X), Srgb(sum.Y), Srgb(sum.Z)));
        }
    }

    /// <summary>間接光の平均 bounced を、同じ面の近くの画素と均す。面の境目と、物の境目は越えない。</summary>
    /// <param name="passes">均す回数。1回ごとに、届く範囲が倍になる。</param>
    private ArrayView<Float3> Soften(int blocks, CameraData view, float weight, int passes)
    {
        soften ??= accelerator.LoadAutoGroupedStreamKernel<Index1D, int, int, float, CameraData, ArrayView<Float3>, ArrayView<int>, ArrayView<float>, ArrayView<Float3>, ArrayView<Float3>>(SoftenBlock);
        softA ??= accelerator.Allocate1D<Float3>(color!.Length);
        softB ??= accelerator.Allocate1D<Float3>(color!.Length);
        var from = bounced!.View;
        for (var pass = 0; pass < passes; pass++)
        {
            var to = pass % 2 == 0 ? softA.View : softB.View;
            soften(blocks, blockSize, 1 << pass, pass == 0 ? weight : 1f, view, from, ids!.View, depth!.View, normal!.View, to);
            from = to;
        }
        return from;
    }

    private static void SoftenBlock(Index1D block, int size, int step, float weight, CameraData camera, ArrayView<Float3> from, ArrayView<int> ids, ArrayView<float> depth, ArrayView<Float3> normal, ArrayView<Float3> to)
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
            var (x, y) = camera.Center(i);
            var (n, point) = (normal[i], camera.Direction(x, y) * depth[i]);
            var (sum, total) = (new Float3(0f, 0f, 0f), 0f);
            for (var row = -2; row <= 2; row++)
                for (var column = -2; column <= 2; column++)
                {
                    var (u, j) = (i % width + column * step, i + (row * width + column) * step);
                    if (u < 0 || u >= width || j < 0 || j >= count || ids[j] != id)
                        continue;
                    var facing = XMath.Max(0f, Float3.Dot(n, normal[j]));
                    var (s, t) = camera.Center(j);
                    var off = XMath.Abs(Float3.Dot(n, camera.Direction(s, t) * depth[j] - point));
                    if (off > 0.01f * depth[i])
                        continue;
                    var near = (row == 0 ? 0.375f : row * row == 1 ? 0.25f : 0.0625f) * (column == 0 ? 0.375f : column * column == 1 ? 0.25f : 0.0625f);
                    var share = near * XMath.Pow(facing, 32f);
                    sum += from[j] * share;
                    total += share;
                }
            to[i] = total > 0f ? sum * (weight / total) : from[i] * weight;
        }
    }
}
