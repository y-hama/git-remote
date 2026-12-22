using ILGPU.Algorithms;

namespace UniPhys.Rendering;

/// <summary>透明な物体の表面での、光の反射と屈折。</summary>
public static class Optics
{
    /// <summary>屈折率 from の側から to の側へ、面の法線との余弦が cos の向きで進む光のうち、反射する割合（フレネルの式、偏光の平均）。</summary>
    public static float Reflectance(float cos, float from, float to)
    {
        var ratio = from / to;
        var square = 1f - ratio * ratio * (1f - cos * cos);
        if (square <= 0f)
            return 1f;
        var beyond = XMath.Sqrt(square);
        var (across, along) = ((from * cos - to * beyond) / (from * cos + to * beyond), (from * beyond - to * cos) / (from * beyond + to * cos));
        return (across * across + along * along) * 0.5f;
    }

    /// <summary>屈折率の比 ratio（手前 ÷ 向こう）の面で曲がった向き（スネルの法則）。n は手前を向く法線。</summary>
    public static Float3 Refracted(Float3 d, Float3 n, float ratio)
    {
        var cos = -Float3.Dot(n, d);
        return (d * ratio + n * (ratio * cos - XMath.Sqrt(XMath.Max(0f, 1f - ratio * ratio * (1f - cos * cos))))).Normalized();
    }

    /// <summary>n の側へ返す、面で反射した向き。補間した法線 shade で面の裏へ向かう時は、元の面の法線を使う。</summary>
    public static Float3 Reflected(Float3 d, Float3 shade, Float3 n)
    {
        var back = d - shade * (2f * Float3.Dot(shade, d));
        return (Float3.Dot(back, n) > 0f ? back : d - n * (2f * Float3.Dot(n, d))).Normalized();
    }
}
