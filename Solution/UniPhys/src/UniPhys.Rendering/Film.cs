using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;

namespace UniPhys.Rendering;

/// <summary>光の量のまま描いた画像を、画面の値に直す。</summary>
/// <remarks>画面は、本物の光の明暗の幅をそのまま出せない。映画のフィルムと同じように、明るすぎる所と暗い所の差を、なだらかに縮める。光をぼかすことはしない。</remarks>
public sealed class Film(Accelerator accelerator)
{
    private readonly Action<Index1D, int, float, ArrayView<Float3>, ArrayView<uint>> develop = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, float, ArrayView<Float3>, ArrayView<uint>>(Develop);

    /// <param name="exposure">光の量に掛ける値。0 なら、縮めずに、光の量をそのまま画面の値にする。</param>
    public void Draw(int blocks, int blockSize, float exposure, ArrayView<Float3> light, ArrayView<uint> color) => develop(blocks, blockSize, exposure, light, color);

    private static void Develop(Index1D block, int size, float exposure, ArrayView<Float3> light, ArrayView<uint> color)
    {
        for (var n = 0; n < size; n++)
        {
            var i = Blocks.Pixel(block, n, size, color.IntLength);
            if (i >= color.IntLength)
                break;
            var c = light[i];
            if (exposure > 0f)
                c = new(Curve(c.X * exposure), Curve(c.Y * exposure), Curve(c.Z * exposure));
            color[i] = RayTracer.Pack(new(RayTracer.Srgb(c.X), RayTracer.Srgb(c.Y), RayTracer.Srgb(c.Z)));
        }
    }

    /// <summary>映画の標準の色の仕上げ（ACES）を近似した曲線（Narkowicz 2015）。</summary>
    private static float Curve(float x) => XMath.Clamp(x * (2.51f * x + 0.03f) / (x * (2.43f * x + 0.59f) + 0.14f), 0f, 1f);
}
