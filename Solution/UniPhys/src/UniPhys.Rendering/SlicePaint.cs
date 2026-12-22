using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>電場と磁場の断面を、強いほど濃い半透明の色で、描き終えた画像に重ねる。</summary>
/// <remarks>物理の光ではなく、見えない量を見せるための描き方。面が交わっていても、画素ごとに奥から順に重ねる。</remarks>
public sealed class SlicePaint(Accelerator accelerator) : IDisposable
{
    /// <summary>最も強い所の不透明さ。</summary>
    private const float strongest = 0.9f;

    private readonly Action<Index1D, int, CameraData, ArrayView<SliceData>, ArrayView<float>, ArrayView<float>, ArrayView<uint>> draw =
        accelerator.LoadAutoGroupedStreamKernel<Index1D, int, CameraData, ArrayView<SliceData>, ArrayView<float>, ArrayView<float>, ArrayView<uint>>(DrawBlock);
    private readonly Input<SliceData> places = new(accelerator);
    private readonly Input<float> values = new(accelerator);

    public void Draw(int blocks, int blockSize, CameraData view, Camera camera, FieldSlice[] slices, ArrayView<float> depth, ArrayView<uint> color)
    {
        var all = new List<SliceData>();
        var numbers = new List<float>();
        foreach (var s in slices)
        {
            var from = camera.Position - s.Pose.Position;
            Vector3D Row(Vector3D axis, double half) => s.Pose.Rotation.Rotate(axis) * (1 / half);
            var (x, y, z) = (Row(Vector3D.UnitX, s.Width / 2), Row(Vector3D.UnitY, s.Height / 2), Row(Vector3D.UnitZ, camera.Focus));
            all.Add(new()
            {
                R0 = Float3.From(x * camera.Focus), R1 = Float3.From(y * camera.Focus), R2 = Float3.From(z * camera.Focus),
                Origin = new((float)Vector3D.Dot(x, from), (float)Vector3D.Dot(y, from), (float)Vector3D.Dot(z, from)),
                X = s.X, Y = s.Y, First = numbers.Count, Signed = s.Signed ? 1 : 0,
                ArrowX = s.Arrows?.X ?? 0, ArrowY = s.Arrows?.Y ?? 0, FirstArrow = numbers.Count + s.Values.Length, Shape = (float)(s.Width / s.Height), Size = (float)(s.Width / camera.Focus),
            });
            numbers.AddRange(s.Values);
            if (s.Arrows is { } needles)
                numbers.AddRange(needles.Items.SelectMany(n => new[] { n.X, n.Y, n.Opacity }));
        }
        draw(blocks, blockSize, view, places.Upload(all), values.Upload(numbers), depth, color);
    }

    public void Dispose()
    {
        places.Dispose();
        values.Dispose();
    }

    private static void DrawBlock(Index1D block, int size, CameraData camera, ArrayView<SliceData> slices, ArrayView<float> values, ArrayView<float> depth, ArrayView<uint> color)
    {
        var end = XMath.Min((block + 1) * size, color.IntLength);
        for (int i = block * size; i < end; i++)
        {
            var (px, py) = camera.Center(i);
            var d = camera.Direction(px, py);
            var c = color[i];
            var light = new Float3(RayTracer.Linear(c & 255), RayTracer.Linear(c >> 8 & 255), RayTracer.Linear(c >> 16 & 255));
            var (last, lastIndex, touched) = (depth[i], slices.IntLength, false);
            for (var k = 0; k < slices.IntLength; k++)
            {
                // まだ重ねていない面のうち、最も奥のもの。同じ距離なら番号の大きい方。
                var (best, chosen) = (0f, -1);
                for (var j = 0; j < slices.IntLength; j++)
                {
                    var away = -slices[j].Origin.Z / Float3.Dot(slices[j].R2, d);
                    if (away > 0f && (away < last || away == last && j < lastIndex) && away >= best)
                        (best, chosen) = (away, j);
                }
                if (chosen < 0)
                    break;
                (last, lastIndex) = (best, chosen);
                var s = slices[chosen];
                var (u, v) = (s.Origin.X + best * Float3.Dot(s.R0, d), s.Origin.Y + best * Float3.Dot(s.R1, d));
                if (!(XMath.Abs(u) <= 1f && XMath.Abs(v) <= 1f))
                    continue;
                var value = Sample(s, u, v, values);
                var hide = strongest * XMath.Min(XMath.Abs(value), 1f);
                var paint = s.Signed == 0 ? new Float3(0.15f, 0.85f, 0.6f) : value > 0f ? new Float3(1f, 0.35f, 0.04f) : new Float3(0.05f, 0.35f, 1f);
                light = light * (1f - hide) + paint * hide;
                if (s.ArrowX > 0)
                {
                    // 画素1つが面の上で覆う幅。斜めから見ると広がる。
                    var slant = XMath.Max(XMath.Abs(Float3.Dot(s.R2, d)), 0.05f);
                    var arrow = 0.9f * Arrow(s, u, v, best * camera.PixelSize / slant / s.Size, values);
                    light = light * (1f - arrow) + new Float3(0.9f, 0.9f, 0.9f) * arrow;
                }
                touched = true;
            }
            if (touched)
                color[i] = RayTracer.Pack(new(RayTracer.Srgb(light.X), RayTracer.Srgb(light.Y), RayTracer.Srgb(light.Z)));
        }
    }

    /// <summary>矢印が画素を覆う割合 × 濃さ。長さは、マス目の短い方の辺を 1 として測る。</summary>
    /// <param name="pixel">画素の幅 ÷ 面の横の長さ。</param>
    private static float Arrow(SliceData s, float u, float v, float pixel, ArrayView<float> values)
    {
        var (x, y) = ((u + 1f) * 0.5f * s.ArrowX, (v + 1f) * 0.5f * s.ArrowY);
        var (i, j) = (XMath.Clamp((int)x, 0, s.ArrowX - 1), XMath.Clamp((int)y, 0, s.ArrowY - 1));
        var at = s.FirstArrow + 3 * (j * s.ArrowX + i);
        var (ax, ay, opacity) = (values[at], values[at + 1], values[at + 2]);
        var length = XMath.Sqrt(ax * ax + ay * ay);
        if (opacity <= 0f || length < 0.05f)
            return 0f;
        // 横の長さを 1 とした、マス目の辺。
        var (w, h) = (1f / s.ArrowX, 1f / (s.Shape * s.ArrowY));
        var side = XMath.Min(w, h);
        var (px, py) = ((x - i - 0.5f) * w / side, (y - j - 0.5f) * h / side);
        var (along, off) = ((px * ax + py * ay) / length, XMath.Abs(py * ax - px * ay) / length);
        // 軸と、先の三角形。先へ行くほど細い。
        var half = 0.42f * length;
        var head = 0.36f * length;
        var width = along > half - head ? 0.42f * (half - along) : 0.035f;
        var outside = XMath.Max(off - width, XMath.Abs(along) - half);
        return opacity * XMath.Clamp(0.5f - outside * side / XMath.Max(pixel, 1e-9f), 0f, 1f);
    }

    /// <summary>まわりの4つの値を、距離に応じて混ぜる。値は、面の端から端までを等分した点にある。</summary>
    private static float Sample(SliceData s, float u, float v, ArrayView<float> values)
    {
        var (x, y) = ((u + 1f) * 0.5f * (s.X - 1), (v + 1f) * 0.5f * (s.Y - 1));
        var (i, j) = (XMath.Clamp((int)x, 0, s.X - 2), XMath.Clamp((int)y, 0, s.Y - 2));
        var (fx, fy) = (x - i, y - j);
        var at = s.First + j * s.X + i;
        return (values[at] * (1f - fx) + values[at + 1] * fx) * (1f - fy) + (values[at + s.X] * (1f - fx) + values[at + s.X + 1] * fx) * fy;
    }
}

/// <summary>断面の置き方。行 R0 と R1 は、カメラ中心の座標から、面の端が ±1 になる座標への変換。R2 は面に垂直な向き。</summary>
public struct SliceData
{
    public Float3 R0, R1, R2, Origin;
    public int X, Y, First, Signed;
    /// <summary>矢印の数。無ければ 0。</summary>
    public int ArrowX, ArrowY, FirstArrow;
    /// <summary>横 ÷ 縦の長さと、横の長さ ÷ 注視距離。</summary>
    public float Shape, Size;
}
