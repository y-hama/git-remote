using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>画面に続けて出す画像で、間接光を、前の画で求めた分と物とカメラの動きに合わせて対応付けて混ぜ、ざらつきを抑える。</summary>
/// <remarks>
/// 推定による補いで、止まった画面に光線を足し始めると捨てる（足した画像は、混ぜる前の画像だけから正しい値へ近づく）。
/// 画素に写る点を物体の座標へ直し、前の画の時の物体の位置へ移して、前の画の画素を求める。別の物体や面が写っていた所は使わない。
/// 明るさが変わった所は、前の画の値を今のまわりの画素のばらつきの範囲へ収めて、残像を抑える。
/// 混ぜるのはざらつきの元になる間接光だけで、直接の光、影、輪郭は今の画のまま。透明な面と鏡は混ぜない。
/// </remarks>
public sealed partial class RayTracer
{
    /// <summary>混ぜる前の画の重みの上限（今の画を 1 として何枚分か）。大きいほどざらつきは減り、変化への遅れが増える。</summary>
    private const float MostAge = 7f;
    /// <summary>前の画の値を収める範囲。今の画のまわりの画素の標準偏差の何倍か。</summary>
    private const float Allowed = 8f;

    private Action<Index1D, int, CameraData, CameraData, ArrayView<ShapeData>, ArrayView<ShapeData>, ArrayView<int>, ArrayView<float>, ArrayView<Float3>, ArrayView<Float3>, ArrayView<Past>, ArrayView<Past>>? blend;
    private Action<Index1D, int, ArrayView<Past>, ArrayView<Float3>>? settle;
    private MemoryBuffer1D<Past, Stride1D.Dense>? past, present;
    private MemoryBuffer1D<Float3, Stride1D.Dense>? mixed;
    private MemoryBuffer1D<ShapeData, Stride1D.Dense>? pastShapes;
    private List<Guid>? pastObjects;
    private CameraData pastView;
    private int frames;
    private int[]? pastLook;

    /// <summary>直前の Render の画像が、前の画を使って推定で補ったものか。</summary>
    public bool Estimated { get; private set; }

    /// <summary>前の画と混ぜるか。</summary>
    public bool Carries { get; set; } = true;

    /// <summary>画素の、混ぜた後の光の量と、次の画で対応を確かめるための値。</summary>
    private struct Past
    {
        public Float3 Light;
        /// <summary>混ぜた枚数。0 なら混ぜていない画素。</summary>
        public float Age;
        public float Depth;
        public int Id;
    }

    /// <summary>前の画を捨てる。</summary>
    private void Forget()
    {
        pastObjects = null;
        Estimated = false;
    }

    private void LoadTemporalKernels()
    {
        blend ??= accelerator.LoadKernel<int, CameraData, CameraData, ArrayView<ShapeData>, ArrayView<ShapeData>, ArrayView<int>, ArrayView<float>, ArrayView<Float3>, ArrayView<Float3>, ArrayView<Past>, ArrayView<Past>>(BlendBlock);
        settle ??= accelerator.LoadKernel<int, ArrayView<Past>, ArrayView<Float3>>(SettleBlock);
    }

    /// <param name="signal">今の画の間接光。</param>
    /// <returns>前の画と混ぜた間接光。</returns>
    private ArrayView<Float3> Accumulate(int blocks, CameraData view, int[] look, List<Guid> objects, List<ShapeData> list, ArrayView<ShapeData> shapes, ArrayView<Float3> signal)
    {
        LoadTemporalKernels();
        var pixels = (int)color!.Length;
        if (past?.Length != pixels)
        {
            past?.Dispose();
            present?.Dispose();
            (past, present) = (accelerator.Allocate1D<Past>(pixels), accelerator.Allocate1D<Past>(pixels));
            pastObjects = null;
        }
        // 物体の並びや画面の大きさが変わると、対応が取れないので、初めからにする。
        var known = pastObjects is not null && pastView.Width == view.Width && pastView.Height == view.Height && pastObjects.SequenceEqual(objects) && pastLook!.AsSpan().SequenceEqual(look);
        if (!known)
        {
            past!.MemSetToZero();
            pastShapes?.Dispose();
            pastShapes = accelerator.Allocate1D<ShapeData>(Math.Max(1, list.Count));
            if (list.Count > 0)
                pastShapes.CopyFromCPU(list.ToArray());
            pastView = view;
        }
        blend!(blocks, blockSize, view, pastView, shapes, pastShapes!.View, ids!.View, depth!.View, normal!.View, signal, past!.View, present!.View);
        mixed ??= accelerator.Allocate1D<Float3>(pixels);
        settle!(blocks, blockSize, present.View, mixed.View);
        (past, present) = (present, past);
        accelerator.Synchronize();
        if (list.Count > 0)
            pastShapes.CopyFromCPU(list.ToArray());
        (pastObjects, pastLook, pastView, Estimated) = ([.. objects], look, view, known);
        return mixed.View;
    }

    /// <summary>明るさを決める物（光源の色、強さ、位置、面の色と光）の値。変われば、前の画は別の明るさの画なので使わない。</summary>
    private static int[] Look(Camera camera, List<LightData> lights, List<ShapeData> shapes)
    {
        var look = new List<int>();
        void Add(double value) => look.Add((int)Math.Round(value * 1000));
        void Color(Float3 c) { Add(c.X); Add(c.Y); Add(c.Z); }
        foreach (var light in lights)
        {
            look.Add((int)light.Kind);
            Color(light.Color);
            Add(light.RangeSquared);
            // 位置はカメラから見た値なので、カメラの移動を戻して比べる。平行光は向きのまま。
            var at = light.Kind is LightKind.Point or LightKind.Area
                ? camera.Position + new Vector3D(light.Vector.X, light.Vector.Y, light.Vector.Z) * camera.Focus
                : new Vector3D(light.Vector.X, light.Vector.Y, light.Vector.Z);
            Add(at.X);
            Add(at.Y);
            Add(at.Z);
        }
        foreach (var shape in shapes)
        {
            Color(shape.Color);
            Color(shape.Emission);
            look.Add((int)shape.Finish);
            Add(shape.Rough);
            look.Add(shape.Pattern);
            Add(shape.Contrast);
            Add(shape.Fineness);
        }
        return [.. look];
    }

    private static void BlendBlock(Index1D block, int size, CameraData camera, CameraData before, ArrayView<ShapeData> shapes, ArrayView<ShapeData> pastShapes,
        ArrayView<int> ids, ArrayView<float> depth, ArrayView<Float3> normal, ArrayView<Float3> signal, ArrayView<Past> past, ArrayView<Past> present)
    {
        var (width, count) = (camera.Width, signal.IntLength);
        for (var k = 0; k < size; k++)
        {
            var i = Blocks.Pixel(block, k, size, count);
            if (i >= count)
                break;
            var id = ids[i];
            var light = signal[i];
            var next = new Past { Light = light, Age = 0f, Depth = depth[i], Id = id };
            if (id >= 0 && shapes[id].Index == 0f && !(shapes[id].Mirrors && shapes[id].Rough == 0f) && shapes[id].Gamma == 0f && camera.Gamma == 0f)
            {
                next.Age = 1f;
                var (x, y) = camera.Center(i);
                var shape = shapes[id];
                // 画素に写る点を物体の座標へ直し、前の画の時の位置へ戻す。
                var local = shape.From(camera.Direction(x, y) * depth[i], 0f);
                var old = pastShapes[id];
                var (a, b, c) = (Float3.Cross(old.R1, old.R2), Float3.Cross(old.R2, old.R0), Float3.Cross(old.R0, old.R1));
                var volume = Float3.Dot(old.R0, a);
                var q = local - old.T;
                var point = (a * q.X + b * q.Y + c * q.Z) * (1f / volume);
                var z = Float3.Dot(point, before.Forward);
                if (z > 0f)
                {
                    var u = Float3.Dot(point, before.Right) / (z * before.PixelSize) + before.Width * 0.5f;
                    var v = before.Height * 0.5f - Float3.Dot(point, before.Up) / (z * before.PixelSize);
                    var (cx, cy) = before.Center(0);
                    (u, v) = (u - cx, v - cy);
                    var (left, top) = ((int)XMath.Floor(u), (int)XMath.Floor(v));
                    var (sum, age, total) = (new Float3(0f, 0f, 0f), 0f, 0f);
                    for (var corner = 0; corner < 4; corner++)
                    {
                        var (column, row) = (left + (corner & 1), top + (corner >> 1));
                        var share = ((corner & 1) == 0 ? 1f - (u - left) : u - left) * ((corner >> 1) == 0 ? 1f - (v - top) : v - top);
                        if (column < 0 || column >= width || row < 0 || row >= before.Height || !(share > 0f))
                            continue;
                        var j = row * width + column;
                        var was = past[j];
                        var (s, t) = before.Center(j);
                        // 同じ物体の、同じ面が写っていた画素だけを使う。
                        if (was.Id != id || !(was.Age > 0f) || XMath.Abs(Float3.Dot(normal[i], before.Direction(s, t) * was.Depth - point)) > 0.01f * was.Depth)
                            continue;
                        sum += was.Light * share;
                        age += was.Age * share;
                        total += share;
                    }
                    if (total > 0.25f)
                    {
                        var (history, frames) = (sum * (1f / total), XMath.Min(age / total, MostAge));
                        // 今の画のまわりの画素の平均とばらつき。
                        var (mean, square, around) = (new Float3(0f, 0f, 0f), new Float3(0f, 0f, 0f), 0f);
                        for (var row = -1; row <= 1; row++)
                            for (var column = -1; column <= 1; column++)
                            {
                                var (m, j) = (i % width + column, i + row * width + column);
                                if (m < 0 || m >= width || j < 0 || j >= count || ids[j] != id)
                                    continue;
                                var one = signal[j];
                                mean += one;
                                square += one.Times(one);
                                around += 1f;
                            }
                        mean *= 1f / around;
                        var spread = square * (1f / around) - mean.Times(mean);
                        var wide = new Float3(XMath.Sqrt(XMath.Max(0f, spread.X)), XMath.Sqrt(XMath.Max(0f, spread.Y)), XMath.Sqrt(XMath.Max(0f, spread.Z))) * Allowed;
                        history = new(XMath.Clamp(history.X, mean.X - wide.X, mean.X + wide.X), XMath.Clamp(history.Y, mean.Y - wide.Y, mean.Y + wide.Y),
                            XMath.Clamp(history.Z, mean.Z - wide.Z, mean.Z + wide.Z));
                        next.Light = history + (light - history) * (1f / (frames + 1f));
                        next.Age = frames + 1f;
                    }
                }
            }
            present[i] = next;
        }
    }

    private static void SettleBlock(Index1D block, int size, ArrayView<Past> present, ArrayView<Float3> signal)
    {
        for (var k = 0; k < size; k++)
        {
            var i = Blocks.Pixel(block, k, size, signal.IntLength);
            if (i >= signal.IntLength)
                break;
            signal[i] = present[i].Light;
        }
    }
}
