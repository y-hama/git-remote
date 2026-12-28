using ILGPU;
using UniPhys.Compute;
using ILGPU.Algorithms;
using ILGPU.Runtime;

namespace UniPhys.Rendering;

/// <summary>光の量のまま描いた画像を、画面の値に直す。</summary>
/// <remarks>画面は、本物の光の明暗の幅をそのまま出せない。映画のフィルムと同じように、明るすぎる所と暗い所の差を、なだらかに縮める。光をぼかすことはしない。</remarks>
public sealed class Film(Accelerator accelerator)
{
    private readonly Action<Index1D, int, float, ArrayView<Float3>, ArrayView<uint>> develop = accelerator.LoadKernel<int, float, ArrayView<Float3>, ArrayView<uint>>(Develop);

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

    /// <summary>画面の階調の曲線が、明るい所を縮め始める光の量。これより暗い所は変えない。</summary>
    public const float Shoulder = 0.76f;
    /// <summary>画面の最も明るい値になる光の量。白い面が表せる量の4倍（露出の2段分）。</summary>
    public const float White = 4f;

    /// <summary>
    /// 画面の階調の曲線。露出を掛けた後の光の量を、画面が表せる 0〜1 に収める。<see cref="Shoulder"/> まではそのまま、
    /// それより明るい所はなだらかに縮め、<see cref="White"/> で 1 にする。最も強い色の値で決めて3色に同じ割合を掛けてから、
    /// 明るいほど白へ近づける（Khronos PBR Neutral の式）。カメラや目と同じで、強い色の光もまぶしい所は白っぽくなり、明るさの差が残る。
    /// </summary>
    public static Float3 Tone(Float3 light)
    {
        var peak = XMath.Max(light.X, XMath.Max(light.Y, light.Z));
        if (!(peak > Shoulder))
            return light;
        const float room = 1f - Shoulder, top = (White - Shoulder) / room;
        var x = XMath.Min((peak - Shoulder) / room, top);
        var shown = Shoulder + room * x * (1f + x / (top * top)) / (1f + x);
        var white = Whitened(peak, shown);
        return light * (shown / peak * (1f - white)) + new Float3(shown, shown, shown) * white;
    }

    /// <summary>光の量の最も強い値が peak の色を shown に縮める時に、白を混ぜる割合。</summary>
    private static float Whitened(float peak, float shown) => 1f - 1f / (0.15f * (peak - shown) + 1f);

    /// <summary><see cref="Tone"/> を通すと shown になる光の量。温度の色のように、画面の色を指定して描く物に使う。</summary>
    public static Float3 Untoned(Float3 shown)
    {
        var peak = XMath.Max(shown.X, XMath.Max(shown.Y, shown.Z));
        if (!(peak > Shoulder))
            return shown;
        const float room = 1f - Shoulder, top = (White - Shoulder) / room;
        var y = XMath.Min((peak - Shoulder) / room, 1f);
        var x = top * top * 0.5f * (y - 1f + XMath.Sqrt((1f - y) * (1f - y) + 4f * y / (top * top)));
        var light = Shoulder + room * x;
        var white = Whitened(light, peak);
        // 白を混ぜた分を引く。指定した色を出すための値なので、弱い色が負になることもある。
        return (shown - new Float3(peak, peak, peak) * white) * (light / (peak * (1f - white)));
    }

    /// <summary>映画の標準の色の仕上げ（ACES）を近似した曲線（Narkowicz 2015）。</summary>
    private static float Curve(float x) => XMath.Clamp(x * (2.51f * x + 0.03f) / (x * (2.43f * x + 0.59f) + 0.14f), 0f, 1f);
}
