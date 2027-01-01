using System.Runtime.CompilerServices;
using UniPhys.Compute;
using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;

namespace UniPhys.Rendering;

/// <summary>間接光。物体に当たって跳ね返った光が、ほかの物体を照らす分を、光線を何度も跳ね返らせて求める。</summary>
public sealed partial class RayTracer
{
    /// <summary>1画素から1枚ごとに追う光の道すじの数。画面と、画素を分けずに保存する画像。</summary>
    internal const int Paths = 4, SavedPaths = 256;
    /// <summary>再生中の画面の、1画素あたりの道すじの数。</summary>
    private const int PlayingPaths = 1;

    /// <summary>光の道すじが物体の表面に当たる回数の上限。明るさへの影響が無くなるよう、十分に大きくする。</summary>
    private const int MostHits = 64;

    /// <summary>この回数より多く跳ね返った道すじは、残りの光の割合に応じた確率で終える。</summary>
    private const int SureBounces = 2;

    private Action<Index1D, int, CameraData, int, int, ArrayView<ShapeData>, ArrayView<LightData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<float>, ArrayView<Float3>>? bounce;
    private Action<Index1D, int, float, ArrayView<Float3>, ArrayView<uint>, ArrayView<Float3>>? brighten;
    /// <summary>止まっている間に求めた、間接光の合計。</summary>
    private MemoryBuffer1D<Float3, Stride1D.Dense>? bounced;

    /// <summary>描き終えた直接の光に、間接光を加える。間接光には、同じ画面で今までに求めた分の平均を使う。</summary>
    /// <param name="sample">同じ画面の何枚目か。0 なら、求めた分を捨てて始める。</param>
    private void AddBounced(int blocks, CameraData view, (List<Guid> Objects, int[] Look)? carried, List<ShapeData> list, int sample, int paths, int passes, ArrayView<ShapeData> shapes, ArrayView<LightData> lights, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> table)
    {
        LoadBounceKernels();
        bounced ??= accelerator.Allocate1D<Float3>(color!.Length);
        bounce!(blocks, blockSize, view, sample, paths, shapes, lights, nodes, triangles, table, bounced.View);
        // 前の画と混ぜた値は別の所に置き、足し合わせる元（bounced）には今の道すじだけを残す。
        var light = bounced.View;
        if (carried is not null)
            light = Accumulate(blocks, view, carried.Value.Look, carried.Value.Objects, list, shapes, light);
        var weight = 1f / (sample + 1);
        if (passes == 0)
            brighten!(blocks, blockSize, weight, light, color!.View, excess!.View);
        else
            brighten!(blocks, blockSize, 1f, Soften(blocks, view, light, weight, passes), color!.View, excess!.View);
    }

    private static void BounceBlock(Index1D block, int size, CameraData camera, int sample, int paths, ArrayView<ShapeData> shapes, ArrayView<LightData> lights,
        ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> table, ArrayView<Float3> sum)
    {
        for (var n = 0; n < size; n++)
        {
            var i = Blocks.Pixel(block, n, size, sum.IntLength);
            if (i >= sum.IntLength)
                break;
            var seed = AreaLight.Mixed((uint)(i + camera.Top * camera.Width) + 0x51633e2du);
            var light = Walk(Ray(camera, i), (camera.Frame + sample) * paths, paths, seed, camera, shapes, lights, nodes, triangles, table) * (1f / paths);
            sum[i] = sample == 0 ? light : sum[i] + light;
        }
    }

    private static void BrightenBlock(Index1D block, int size, float weight, ArrayView<Float3> sum, ArrayView<uint> color, ArrayView<Float3> excess)
    {
        for (var n = 0; n < size; n++)
        {
            var i = Blocks.Pixel(block, n, size, color.IntLength);
            if (i >= color.IntLength)
                break;
            Keep(i, Held(color[i], excess[i]) + sum[i] * weight, color, excess);
        }
    }

    /// <summary>カメラから ray の向きへ光を逆にたどり、2つ以上の面で跳ね返って届く光の量を、paths 本の道すじについて足し合わせる。</summary>
    /// <param name="first">初めの道すじが、何本目か。</param>
    /// <remarks>
    /// 道すじが終わった画素は、まわりの画素を待たずに次の道すじを始める（1つのループで順にたどる）。GPU は隣り合う画素を組にして
    /// 同じ命令を実行するので、道すじごとのループにすると、本ごとに組の中で最も長い道すじを待つ。結果は変わらない。
    /// </remarks>
    /// <remarks>
    /// 光源が直接照らす分は、面に当たるたびに光源へ光線を飛ばして足す。だから、光源そのものに当たった時の光は足さない。
    /// 熱い物が出す光は、道すじがその物に当たった時に足す。
    /// 光速に近い物体と、温度を色で表した物体からは、間接光を求めない。
    /// </remarks>
    [MethodImpl(MethodImplOptions.NoInlining)]
    internal static Float3 Walk(Float3 ray, int first, int paths, uint seed, CameraData camera, ArrayView<ShapeData> shapes, ArrayView<LightData> lights, ArrayView<BvhNode> nodes, ArrayView<TriangleData> triangles, ArrayView<float> table, Float3 origin = default)
    {
        var total = new Float3(0f, 0f, 0f);
        var (start, left, light, d) = (origin, new Float3(1f, 1f, 1f), new Float3(0f, 0f, 0f), ray);
        var (inside, length, bounces, on, mirrored) = (-1, 0f, 0, 1, 0);
        var (done, step) = (0, 0);
        // どの道すじも、初めは同じ光線なので、最初に当たる面は1回だけ求めて使い回す。
        var (first0, firstId) = (default(Hit), -1);
        while (done < paths)
        {
            var k = first + done;
            var (hit, id) = step == 0 && done > 0 ? (first0, firstId) : Nearest(start, d, length, camera.PixelSize, shapes, nodes, triangles);
            if (step == 0)
                (first0, firstId) = (hit, id);
            on = id >= 0 ? 1 : 0;
            // 周りの光は、道すじが物から外れて抜けた時に足す。最初の面に当たる前に抜ける分は、もう描いてある。
            // 明るい向きが偏った周りの光は、面に当たるたびに向きを選んで足すので、映る面を経た時だけ足す。
            if (on == 0 && bounces > 0)
                for (var i = 0; i < lights.IntLength; i++)
                    if (lights[i].Kind == LightKind.Surroundings && (lights[i].Volume != 0f || mirrored != 0))
                        light += left.Times(Background(d, lights, table));
            // 影だけを受ける面に当たった道すじは、後ろの周りの光を受けて終える。影の光線はこの面に遮られるので、二重にならない。
            var caught = on != 0 && shapes[id].Catcher != 0;
            if (caught)
            {
                if (bounces > 0)
                    light += left.Times(Background(d, lights, table));
                on = 0;
            }
            if (on != 0)
            {
                ref var shape = ref shapes[id];
                length += hit.T;
                if (inside >= 0)
                    left = left.Times(shapes[inside].Remaining(hit.T));
                var (n, shade) = Facing(hit, d);
                if (Float3.Dot(shade, d) >= 0f)
                    shade = n;
                var p = start + d * hit.T;
                // 初めの面では、むらなく並ぶ向きを選ぶ。同じ列を次の面にも使うと、向きどうしが連動して、何本足しても正しい値に近づかない。
                var chance = AreaLight.Mixed(AreaLight.Mixed(seed + (uint)k) + (uint)step * 0x9E3779B9u);
                var (u, v) = AreaLight.Spread(step == 0 ? k : 0, step == 0 ? seed : chance);
                if (shape.IsGuide != 0 && bounces > 0)
                    // 容器の縁の棒は、見やすくするための物なので、光を遮らない。
                    start = Leave(p, d, length, camera);
                else if (shape.Index != 0f)
                {
                    // 反射と屈折のどちらを追うかを、その割合の確率で選ぶ。
                    var leaves = id == inside;
                    var (from, to) = (inside >= 0 ? shapes[inside].Index : 1f, leaves ? 1f : shape.Index);
                    var back = u < Optics.Reflectance(-Float3.Dot(shade, d), from, to);
                    mirrored = 0;
                    d = back ? Optics.Reflected(d, shade, n) : Optics.Refracted(d, shade, from / to);
                    inside = back ? inside : leaves ? -1 : id;
                    start = Leave(p, d, length, camera);
                }
                else if (shape.HeatX > 0 && shape.Glow == 0f || shape.Gamma != 0f)
                    on = 0;
                else
                {
                    // 熱い物の光は、光線が当たった時に足す。最初の面から出る分は、もう描いてある。
                    if (shape.Glow > 0f && bounces > 0)
                        light += left.Times(Glowing(shape, p, table));
                    // 面の光源が映る面を経て照らす光は、光源へ飛ばす光線では拾えないので、道すじが光源に当たった時に足す。
                    if (mirrored != 0 && bounces > 0 && shape.Source > 0 && lights[shape.Source - 1].Kind == LightKind.Area)
                        light += left.Times(shape.Emission);
                    // 映る面では、鏡のように返る割合の確率で反射し、残りは面の色で散らばる。期待値は、両方を足したものになる。
                    var share = shape.Mirrored(-Float3.Dot(shade, d));
                    var odds = shape.Finish == SurfaceFinish.Metal && shape.Mirrors ? 1f : XMath.Max(share.X, XMath.Max(share.Y, share.Z));
                    if (odds > 0f && (int)(AreaLight.Mixed(chance + 0x6C8E9CF5u) >> 8) * (1f / (1 << 24)) < odds)
                    {
                        var to = Optics.Reflected(d, shade, n);
                        if (shape.Rough > 0f && shape.Mirrors)
                        {
                            var (a, b) = AreaLight.Spread(0, AreaLight.Mixed(chance + 0x1B873593u));
                            (to, share) = Scattered(shape, shade, d * -1f, a, b, table);
                            on = Float3.Dot(to, n) > 0f ? 1 : 0;
                        }
                        left = left.Times(share) * (1f / odds);
                        d = to;
                        start = Leave(p, d, length, camera);
                        mirrored = 1;
                    }
                    else
                    {
                        mirrored = 0;
                        // 道のりは跳ね返るたびに延びるので、カメラからの距離で決める。
                        start = p + n * (p.Length() * camera.PixelSize * 0.5f);
                        left = left.Times(SurfacePattern.Painted(shape, p, length, length * camera.PixelSize));
                        // 最初の面を光源が直接照らす分は、もう描いてある。
                        if (bounces > 0)
                            light += left.Times(Gather(id, start, shade, length, 2, shapes, lights, nodes, triangles, table));
                        bounces++;
                        // 傾きの余弦に比例して次の向きを選ぶと、届いた光の平均が、そのまま面の明るさになる。
                        var (wide, turn) = (XMath.Sqrt(u), 2f * XMath.PI * v);
                        d = AreaLight.Turned(shade, wide * XMath.Cos(turn), wide * XMath.Sin(turn), XMath.Sqrt(XMath.Max(0f, 1f - u))).Normalized();
                        // 滑らかにつないだ法線では、面の裏へ向かうことがある。
                        on = Float3.Dot(d, n) > 0f ? 1 : 0;
                        if (bounces > SureBounces)
                        {
                            var keep = XMath.Min(1f, XMath.Max(left.X, XMath.Max(left.Y, left.Z)));
                            on = (int)(AreaLight.Mixed(chance + 0x2545F491u) >> 8) * (1f / (1 << 24)) < keep ? on : 0;
                            left *= 1f / XMath.Max(keep, 1e-6f);
                        }
                    }
                }
            }
            step++;
            if (on == 0 || step >= MostHits)
            {
                total += light;
                done++;
                (start, left, light, d) = (origin, new Float3(1f, 1f, 1f), new Float3(0f, 0f, 0f), ray);
                (inside, length, bounces, on, mirrored, step) = (-1, 0f, 0, 1, 0, 0);
            }
        }
        return total;
    }

    private void LoadBounceKernels()
    {
        bounce ??= accelerator.LoadKernel<int, CameraData, int, int, ArrayView<ShapeData>, ArrayView<LightData>, ArrayView<BvhNode>, ArrayView<TriangleData>, ArrayView<float>, ArrayView<Float3>>(BounceBlock);
        brighten ??= accelerator.LoadKernel<int, float, ArrayView<Float3>, ArrayView<uint>, ArrayView<Float3>>(BrightenBlock);
    }
}
