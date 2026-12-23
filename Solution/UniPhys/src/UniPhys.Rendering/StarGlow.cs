using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>自分で光る星を、画面の上での大きさが決まった、にじんだ点として、描き終えた画像に重ねる。</summary>
/// <remarks>
/// 本物の星は画素よりはるかに小さいので、目やカメラでも、にじみの形と明るさだけが見える。明るさは距離の2乗に反比例し、重なった星の光は足し合わせる。
/// 手前に物体がある所では隠れる。光線を追わないので、多くの星があっても速い。
/// </remarks>
public sealed class StarGlow(Accelerator accelerator) : IDisposable
{
    /// <summary>にじみの幅（標準偏差） ÷ 画面の短辺と、画素を単位とした下限。</summary>
    private const float width = 0.0011f, narrowest = 0.65f;
    /// <summary>光の量を整数で足すための倍率。星の順番によらず、同じ画像になる。</summary>
    private const float unit = 4096f;

    private readonly Action<Index1D, int, int, CameraData, float, float, ArrayView<GlowData>, ArrayView<float>, ArrayView<int>> spread =
        accelerator.LoadAutoGroupedStreamKernel<Index1D, int, int, CameraData, float, float, ArrayView<GlowData>, ArrayView<float>, ArrayView<int>>(SpreadBlock);
    private readonly Action<Index1D, int, ArrayView<int>, ArrayView<uint>> mix = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, ArrayView<int>, ArrayView<uint>>(MixBlock);
    private readonly Input<GlowData> input = new(accelerator);
    private MemoryBuffer1D<int, Stride1D.Dense>? sums;

    /// <param name="groups">星の位置（ワールド座標）と色。</param>
    public void Draw(int blocks, int blockSize, CameraData view, Camera camera, IReadOnlyList<(Surface Stars, Vector3D Color)> groups, ArrayView<float> depth, ArrayView<uint> color)
    {
        var stars = new List<GlowData>(groups.Sum(g => g.Stars.Vertices.Length));
        foreach (var (surface, tint) in groups)
        {
            var (places, tints) = (surface.Vertices, surface.Tints);
            // 数が多いほど1つを暗くし、全体の明るさが大きく変わらないようにする。
            var strength = Math.Min(2, 0.8 * Math.Sqrt(3000.0 / places.Length));
            var light = tint * strength;
            stars.AddRange(places.Select((p, i) => new GlowData { Place = Float3.From((p - camera.Position) * (1 / camera.Focus)), Light = Float3.From(tints.Length > 0 ? new(light.X * tints[i].X, light.Y * tints[i].Y, light.Z * tints[i].Z) : light) }));
        }
        if (stars.Count == 0)
            return;
        if (sums is null || sums.Length < 3 * color.Length)
        {
            sums?.Dispose();
            sums = accelerator.Allocate1D<int>(3 * color.Length);
        }
        var sum = sums.View.SubView(0, 3 * color.Length).AsContiguous();
        sum.MemSetToZero();
        var sigma = Math.Max(width * 2 * (float)Math.Tan(camera.Fov / 2) / view.PixelSize, narrowest * view.LineWidth);
        spread((stars.Count + blockSize - 1) / blockSize, blockSize, stars.Count, view, sigma, unit, input.Upload(stars), depth, sum);
        mix(blocks, blockSize, sum, color);
    }

    public void Dispose()
    {
        input.Dispose();
        sums?.Dispose();
    }

    private static void SpreadBlock(Index1D block, int size, int count, CameraData camera, float sigma, float unit, ArrayView<GlowData> stars, ArrayView<float> depth, ArrayView<int> sum)
    {
        var rows = depth.IntLength / camera.Width;
        var (originX, originY) = camera.Center(0);
        var end = XMath.Min((block + 1) * size, count);
        for (int i = block * size; i < end; i++)
        {
            var star = stars[i];
            var ahead = Float3.Dot(star.Place, camera.Forward);
            if (ahead <= 1e-6f)
                continue;
            // 画像の中での位置。帯の左上の画素の中心を原点とする。
            var x = Float3.Dot(star.Place, camera.Right) / (ahead * camera.PixelSize) + camera.Width * 0.5f - originX;
            var y = camera.Height * 0.5f - Float3.Dot(star.Place, camera.Up) / (ahead * camera.PixelSize) - originY;
            var reach = 3f * sigma;
            if (!(x > -reach && y > -reach && x < camera.Width + reach && y < rows + reach))
                continue;
            var away = star.Place.Length();
            var bright = star.Light * (unit * XMath.Min(1f / (away * away), 4f));
            var (left, right) = (XMath.Max((int)XMath.Ceiling(x - reach), 0), XMath.Min((int)XMath.Floor(x + reach), camera.Width - 1));
            var (top, bottom) = (XMath.Max((int)XMath.Ceiling(y - reach), 0), XMath.Min((int)XMath.Floor(y + reach), rows - 1));
            for (var v = top; v <= bottom; v++)
                for (var u = left; u <= right; u++)
                {
                    var at = v * camera.Width + u;
                    if (depth[at] < away)
                        continue;
                    var share = XMath.Exp(-((u - x) * (u - x) + (v - y) * (v - y)) / (2f * sigma * sigma));
                    Atomic.Add(ref sum[3 * at], (int)(bright.X * share));
                    Atomic.Add(ref sum[3 * at + 1], (int)(bright.Y * share));
                    Atomic.Add(ref sum[3 * at + 2], (int)(bright.Z * share));
                }
        }
    }

    private static void MixBlock(Index1D block, int size, ArrayView<int> sum, ArrayView<uint> color)
    {
        var end = XMath.Min((block + 1) * size, color.IntLength);
        for (int i = block * size; i < end; i++)
        {
            if ((sum[3 * i] | sum[3 * i + 1] | sum[3 * i + 2]) == 0)
                continue;
            var c = color[i];
            color[i] = RayTracer.Pack(new(
                RayTracer.Srgb(Over(RayTracer.Linear(c & 255), sum[3 * i])),
                RayTracer.Srgb(Over(RayTracer.Linear(c >> 8 & 255), sum[3 * i + 1])),
                RayTracer.Srgb(Over(RayTracer.Linear(c >> 16 & 255), sum[3 * i + 2]))));
        }
    }

    /// <summary>重なった光が白く飛ばないよう、明るい所ほど増え方を抑えて足す。</summary>
    private static float Over(float below, int light) => below + (1f - below) * (1f - XMath.Exp(-light / unit));
}

/// <summary>星の位置（カメラが原点、注視距離が1）と、注視距離にある時の明るさ。</summary>
public struct GlowData
{
    public Float3 Place, Light;
}
