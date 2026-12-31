using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Compute;

namespace UniPhys.Rendering;

/// <summary>ざらついた面の映り込みだけのノイズ除去。画面の初めの画像に使う（Project.md §5.3 の手段3）。</summary>
/// <remarks>
/// 面の色、影、ハイライトは均さない。映り込みを別の画像に求め、同じ物体の同じ面の中で、明るさの差が光線の数によるばらつきの程度に収まる画素どうしを平均する。
/// ばらつきの小さい所にある境目は残る。足した画像と保存する静止画には使わない。
/// </remarks>
public sealed partial class RayTracer
{
    /// <summary><see cref="CameraData.GlossRays"/> がこの値なら、最初に見えるざらついた面の映り込みは、後で別に求める。</summary>
    private const int SeparateReflections = -1;

    /// <summary>均してよい明るさの差。ばらつきの標準偏差の何倍か。</summary>
    private const float Tolerance = 1f;

    private Action<Index1D, int, CameraData, ArrayView<ShapeData>, ArrayView<LightData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<float>, ArrayView<int>, ArrayView<Float3>, ArrayView<float>>? reflect;
    private Action<Index1D, int, int, CameraData, ArrayView<ShapeData>, ArrayView<Float3>, ArrayView<Float3>, ArrayView<int>, ArrayView<float>, ArrayView<Float3>, ArrayView<Float3>>? level;
    private Action<Index1D, int, int, ArrayView<Float3>, ArrayView<float>, ArrayView<int>, ArrayView<Float3>>? prepare;
    private MemoryBuffer1D<Float3, Stride1D.Dense>? toneGuide;
    private MemoryBuffer1D<Float3, Stride1D.Dense>? reflected;
    private MemoryBuffer1D<float, Stride1D.Dense>? variance;

    private void LoadGlossKernels()
    {
        reflect ??= accelerator.LoadKernel<int, CameraData, ArrayView<ShapeData>, ArrayView<LightData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<float>, ArrayView<int>, ArrayView<Float3>, ArrayView<float>>(ReflectBlock);
        level ??= accelerator.LoadKernel<int, int, CameraData, ArrayView<ShapeData>, ArrayView<Float3>, ArrayView<Float3>, ArrayView<int>, ArrayView<float>, ArrayView<Float3>, ArrayView<Float3>>(LevelBlock);
        prepare ??= accelerator.LoadKernel<int, int, ArrayView<Float3>, ArrayView<float>, ArrayView<int>, ArrayView<Float3>>(GuideToneBlock);
        brighten ??= accelerator.LoadKernel<int, float, ArrayView<Float3>, ArrayView<uint>, ArrayView<Float3>>(BrightenBlock);
    }

    /// <summary>映り込みを求めてノイズを除き、映り込み抜きで描いた画像に加える。</summary>
    private void DenoiseGloss(int blocks, CameraData view, ArrayView<ShapeData> shapes, ArrayView<LightData> lights, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> table)
    {
        LoadGlossKernels();
        toneGuide ??= accelerator.Allocate1D<Float3>(color!.Length);
        reflected ??= accelerator.Allocate1D<Float3>(color!.Length);
        variance ??= accelerator.Allocate1D<float>(color!.Length);
        softA ??= accelerator.Allocate1D<Float3>(color!.Length);
        softB ??= accelerator.Allocate1D<Float3>(color!.Length);
        reflect!(blocks, blockSize, view with { GlossRays = 0 }, shapes, lights, nodes, triangles, table, ids!.View, reflected.View, variance.View);
        prepare!(blocks, blockSize, view.Width, reflected.View, variance.View, ids.View, toneGuide.View);
        var from = reflected.View;
        for (var pass = 0; pass < 3; pass++)
        {
            var to = pass % 2 == 0 ? softA.View : softB.View;
            level!(blocks, blockSize, 1 << pass, view, shapes, from, toneGuide.View, ids.View, depth!.View, normal!.View, to);
            from = to;
        }
        brighten!(blocks, blockSize, 1f, from, color!.View, excess!.View);
    }

    private static void ReflectBlock(Index1D block, int size, CameraData camera, ArrayView<ShapeData> shapes, ArrayView<LightData> lights,
        ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> warmth, ArrayView<int> ids, ArrayView<Float3> reflected, ArrayView<float> variance)
    {
        for (var k = 0; k < size; k++)
        {
            var i = Blocks.Pixel(block, k, size, reflected.IntLength);
            if (i >= reflected.IntLength)
                break;
            var found = (Mean: new Float3(0f, 0f, 0f), Variance: 0f);
            var id = ids[i];
            if (id >= 0 && shapes[id].Index == 0f && shapes[id].Mirrors && shapes[id].Rough > 0f)
            {
                var d = Ray(camera, i);
                var (hit, seen) = Nearest(new(0f, 0f, 0f), d, 0f, camera.PixelSize, shapes, nodes, triangles);
                if (seen == id)
                {
                    var (n, shade) = Facing(hit, d);
                    if (!(Float3.Dot(shade, d) < 0f))
                        shade = n;
                    found = Mirrored(shapes[id], d * hit.T, n, shade, d * -1f, hit.T, camera.Shift(d), camera, shapes, lights, nodes, triangles, warmth);
                }
            }
            (reflected[i], variance[i]) = (found.Mean, found.Variance);
        }
    }

    /// <summary>光の量の平方根で表した明るさ。画面の値にほぼ比例する。</summary>
    private static float Tone(Float3 light) => XMath.Sqrt(XMath.Min(0.3f * light.X + 0.6f * light.Y + 0.1f * light.Z, 1f));

    /// <summary>
    /// 均す時の手がかり。まわりの 5×5 画素の明るさの平均（X）と、ばらつきの平均（Y）。1画素の値は当てにならないので、平均を使う。
    /// 画素そのものの明るさで選ばないので、飛び抜けた明るい値も捨てずに周りへ配られ、光の量は保たれる。
    /// </summary>
    private static void GuideToneBlock(Index1D block, int size, int width, ArrayView<Float3> from, ArrayView<float> variance, ArrayView<int> ids, ArrayView<Float3> guide)
    {
        var count = from.IntLength;
        for (var k = 0; k < size; k++)
        {
            var i = Blocks.Pixel(block, k, size, count);
            if (i >= count)
                break;
            var (tone, spread, around) = (0f, 0f, 0);
            for (var row = -2; row <= 2; row++)
                for (var column = -2; column <= 2; column++)
                {
                    var (u, j) = (i % width + column, i + row * width + column);
                    if (u < 0 || u >= width || j < 0 || j >= count || ids[j] != ids[i])
                        continue;
                    tone += Tone(from[j]);
                    spread += variance[j];
                    around++;
                }
            guide[i] = new(tone / around, spread / around, 0f);
        }
    }

    /// <summary>step 画素おきの 5×5 画素を、面と明るさの近さで重みを付けて平均する（à-trous）。</summary>
    private static void LevelBlock(Index1D block, int size, int step, CameraData camera, ArrayView<ShapeData> shapes, ArrayView<Float3> from, ArrayView<Float3> guide,
        ArrayView<int> ids, ArrayView<float> depth, ArrayView<Float3> normal, ArrayView<Float3> to)
    {
        var (width, count) = (camera.Width, from.IntLength);
        for (var k = 0; k < size; k++)
        {
            var i = Blocks.Pixel(block, k, size, count);
            if (i >= count)
                break;
            var id = ids[i];
            // 鏡のようにくっきり映る面は、均さない。
            // 滑らかに近い面ほど映り込みの細部がくっきりするので、均す広さを狭くする。
            if (id < 0 || !(shapes[id].Rough >= GrainyFrom) || step > 2 && shapes[id].Rough < 0.1f)
            {
                to[i] = from[i];
                continue;
            }
            var allowed = Tolerance * XMath.Sqrt(guide[i].Y) + 0.004f;
            var (x, y) = camera.Center(i);
            var (n, point, tone) = (normal[i], camera.Direction(x, y) * depth[i], guide[i].X);
            var (sum, total) = (new Float3(0f, 0f, 0f), 0f);
            for (var row = -2; row <= 2; row++)
                for (var column = -2; column <= 2; column++)
                {
                    var (u, j) = (i % width + column * step, i + (row * width + column) * step);
                    if (u < 0 || u >= width || j < 0 || j >= count || ids[j] != id)
                        continue;
                    var (s, t) = camera.Center(j);
                    if (XMath.Abs(Float3.Dot(n, camera.Direction(s, t) * depth[j] - point)) > 0.01f * depth[i])
                        continue;
                    var near = (row == 0 ? 0.375f : row * row == 1 ? 0.25f : 0.0625f) * (column == 0 ? 0.375f : column * column == 1 ? 0.25f : 0.0625f);
                    var apart = (guide[j].X - tone) / allowed;
                    var share = near * XMath.Pow(XMath.Max(0f, Float3.Dot(n, normal[j])), 32f) * XMath.Exp(-apart * apart);
                    sum += from[j] * share;
                    total += share;
                }
            to[i] = total > 0f ? sum * (1f / total) : from[i];
        }
    }
}
