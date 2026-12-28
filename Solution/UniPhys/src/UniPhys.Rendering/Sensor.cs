using ILGPU.Algorithms;

namespace UniPhys.Rendering;

/// <summary>
/// 撮像素子の雑音。画面の白にあたる光の量で、画素の色ごとに electrons 個の電子がたまるとし、光の粒の数のばらつき（ポアソン分布）と、
/// 読み出し雑音（標準偏差 read [電子] の正規分布）を加える。階調の曲線を通す前の光の量に使う。
/// </summary>
/// <remarks>画面、カメラの映像、静止画、録画、学習のカメラが、同じこの式を使う。色の並び（ベイヤー配列）と、素子の感度のむらは含めない。</remarks>
public static class Sensor
{
    /// <summary>これより少ない電子の数は、ポアソン分布をそのまま引く。多い数は、同じ平均と分散の正規分布にする。</summary>
    private const float Few = 30f;

    /// <param name="seed">画素と画像ごとに変える乱数の種。同じ種なら同じ雑音になる。</param>
    public static Float3 Read(Float3 light, float electrons, float read, uint seed) => electrons > 0f
        ? new(Count(light.X, electrons, read, seed), Count(light.Y, electrons, read, seed + 0x9E3779B9u), Count(light.Z, electrons, read, seed + 0x3C6EF372u))
        : light;

    private static float Uniform(uint state) => ((AreaLight.Mixed(state) >> 8) + 0.5f) * (1f / (1 << 24));

    private static float Count(float light, float electrons, float read, uint seed)
    {
        var mean = XMath.Max(0f, light) * electrons;
        var normal = XMath.Sqrt(-2f * XMath.Log(Uniform(seed))) * XMath.Cos(2f * XMath.PI * Uniform(seed + 0x6C8E9CF5u));
        float count;
        if (mean < Few)
        {
            // 累積の確率が、一様な乱数を超える所まで数える。
            var u = Uniform(seed + 0x2545F491u);
            var term = XMath.Exp(-mean);
            var sum = term;
            count = 0f;
            while (u > sum && count < 100f)
            {
                count++;
                term *= mean / count;
                sum += term;
            }
        }
        else
            count = mean + XMath.Sqrt(mean) * normal;
        var second = XMath.Sqrt(-2f * XMath.Log(Uniform(seed + 0x1B873593u))) * XMath.Cos(2f * XMath.PI * Uniform(seed + 0x7F4A7C15u));
        return XMath.Max(0f, (count + read * second) / electrons);
    }

    /// <summary>画像の番号 frame の、画素 pixel の種。</summary>
    public static uint Seed(uint pixel, uint frame) => AreaLight.Mixed(AreaLight.Mixed(pixel + 0x51633e2du) + frame * 0x9E3779B9u);
}
