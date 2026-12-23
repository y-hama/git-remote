using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;

namespace UniPhys.Rendering;

/// <summary>光の量のまま描いた画像を、画面の値に直す。明るい光は、レンズの中で周りににじむ。</summary>
/// <remarks>にじみは、画像を 1/4、1/16、1/64 に縮めてぼかしたものの和で表す。大きな画像を帯に分けて描く時も、縮めた全体から作るので、継ぎ目が出ない。</remarks>
public sealed class Glare(Accelerator accelerator) : IDisposable
{
    public const int Shrinking = 4;
    private const int levels = 3, reach = 6;
    /// <summary>にじみの元にする明るさの上限。1画素だけの強い光が、画面全体を白くしないようにする。</summary>
    private const float brightest = 12f;

    private readonly Action<Index1D, int, int, int, int, ArrayView<Float3>, ArrayView<Float3>> shrink = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, int, int, int, ArrayView<Float3>, ArrayView<Float3>>(Shrink);
    private readonly Action<Index1D, int, int, int, ArrayView<Float3>, ArrayView<Float3>> blur = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, int, int, ArrayView<Float3>, ArrayView<Float3>>(Blur);
    private readonly Action<Index1D, int, CameraData, float, ArrayView<Float3>, ArrayView<Float3>, ArrayView<Float3>, ArrayView<Float3>, ArrayView<uint>> develop =
        accelerator.LoadAutoGroupedStreamKernel<Index1D, int, CameraData, float, ArrayView<Float3>, ArrayView<Float3>, ArrayView<Float3>, ArrayView<Float3>, ArrayView<uint>>(Develop);
    private readonly MemoryBuffer1D<Float3, Stride1D.Dense>?[] halos = new MemoryBuffer1D<Float3, Stride1D.Dense>?[levels];
    private MemoryBuffer1D<Float3, Stride1D.Dense>? spare;

    public static int Shrunk(int size) => (size + Shrinking - 1) / Shrinking;

    /// <summary>画像全体の光から、にじみを作る。</summary>
    /// <param name="small">light が、もう 1/4 に縮めたものか。</param>
    /// <param name="width">light の幅。</param>
    public void Spread(ArrayView<Float3> light, int width, int height, bool small)
    {
        for (var i = 0; i < levels; i++)
        {
            var (w, h) = i == 0 && small ? (width, height) : (Shrunk(width), Shrunk(height));
            Hold(ref halos[i], w * h);
            Hold(ref spare, w * h);
            var halo = halos[i]!.View.SubView(0, w * h).AsContiguous();
            var other = spare!.View.SubView(0, w * h).AsContiguous();
            shrink(w * h, width, height, w, i == 0 && small ? 1 : Shrinking, light, halo);
            blur(w * h, w, h, 0, halo, other);
            blur(w * h, w, h, 1, other, halo);
            (light, width, height) = (halo, w, h);
        }
    }

    /// <param name="strength">にじみの強さ。0 なら、光の量をそのまま画面の値にする。</param>
    public void Draw(int blocks, int blockSize, CameraData view, float strength, ArrayView<Float3> light, ArrayView<uint> color)
    {
        for (var i = 0; i < levels; i++)
            Hold(ref halos[i], 1);
        develop(blocks, blockSize, view, strength, light, halos[0]!.View, halos[1]!.View, halos[2]!.View, color);
    }

    private void Hold(ref MemoryBuffer1D<Float3, Stride1D.Dense>? buffer, int count)
    {
        if (buffer is not null && buffer.Length >= count)
            return;
        buffer?.Dispose();
        buffer = accelerator.Allocate1D<Float3>(count);
    }

    public void Dispose()
    {
        foreach (var halo in halos)
            halo?.Dispose();
        spare?.Dispose();
    }

    private static void Shrink(Index1D index, int width, int height, int across, int times, ArrayView<Float3> from, ArrayView<Float3> to)
    {
        var (x, y) = (index % across * times, index / across * times);
        var (sum, count) = (new Float3(0f, 0f, 0f), 0);
        for (var v = y; v < XMath.Min(y + times, height); v++)
            for (var u = x; u < XMath.Min(x + times, width); u++)
            {
                var c = from[v * width + u];
                sum += c * XMath.Min(1f, brightest / XMath.Max(XMath.Max(c.X, c.Y), XMath.Max(c.Z, 1e-6f)));
                count++;
            }
        to[index] = sum * (1f / XMath.Max(count, 1));
    }

    private static void Blur(Index1D index, int width, int height, int axis, ArrayView<Float3> from, ArrayView<Float3> to)
    {
        var (x, y) = (index % width, index / width);
        var (sum, total) = (new Float3(0f, 0f, 0f), 0f);
        for (var k = -reach; k <= reach; k++)
        {
            var (u, v) = (axis == 0 ? x + k : x, axis == 0 ? y : y + k);
            var weight = XMath.Exp(-k * k / 8f);
            total += weight;
            if (u >= 0 && v >= 0 && u < width && v < height)
                sum += from[v * width + u] * weight;
        }
        to[index] = sum * (1f / total);
    }

    private static Float3 Smooth(float x, float y, int width, int height, ArrayView<Float3> halo)
    {
        (x, y) = (XMath.Clamp(x - 0.5f, 0f, width - 1f), XMath.Clamp(y - 0.5f, 0f, height - 1f));
        var (i, j) = (XMath.Min((int)x, XMath.Max(width - 2, 0)), XMath.Min((int)y, XMath.Max(height - 2, 0)));
        var (u, v, right, down) = (x - i, y - j, width > 1 ? 1 : 0, height > 1 ? width : 0);
        var at = j * width + i;
        return (halo[at] * (1f - u) + halo[at + right] * u) * (1f - v) + (halo[at + down] * (1f - u) + halo[at + down + right] * u) * v;
    }

    private static void Develop(Index1D block, int size, CameraData camera, float strength, ArrayView<Float3> light, ArrayView<Float3> near, ArrayView<Float3> middle, ArrayView<Float3> far, ArrayView<uint> color)
    {
        var end = XMath.Min((block + 1) * size, color.IntLength);
        for (var i = block * size; i < end; i++)
        {
            var c = light[i];
            if (strength > 0f)
            {
                var (x, y) = ((i % camera.Width + 0.5f) / Shrinking, (camera.Top + i / camera.Width + 0.5f) / Shrinking);
                var (w0, h0) = (Shrunk(camera.Width), Shrunk(camera.Height));
                var (w1, h1) = (Shrunk(w0), Shrunk(h0));
                var halo = Smooth(x, y, w0, h0, near) * 0.55f + Smooth(x / Shrinking, y / Shrinking, w1, h1, middle) * 0.3f
                    + Smooth(x / (Shrinking * Shrinking), y / (Shrinking * Shrinking), Shrunk(w1), Shrunk(h1), far) * 0.12f;
                c = c * (1f - 0.5f * strength) + halo * (0.9f * strength);
                // 明るい所ほど増え方を抑える。色の比を保ちながら、とても明るい所は白に近づける。
                var most = XMath.Max(XMath.Max(c.X, c.Y), XMath.Max(c.Z, 1e-6f));
                var shown = 1f - XMath.Exp(-1.1f * most);
                var white = shown * shown * shown * shown * 0.55f;
                c = c * (shown / most * (1f - white)) + new Float3(shown, shown, shown) * white;
            }
            color[i] = RayTracer.Pack(new(RayTracer.Srgb(c.X), RayTracer.Srgb(c.Y), RayTracer.Srgb(c.Z)));
        }
    }
}
