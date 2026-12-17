using ILGPU;

namespace Env3D.Rendering;

/// <summary>発光の模様の画像 (正距円筒) の大きさと倍率。</summary>
public struct GpuSky
{
    public int Kind;
    public float Scale;
    public float Cr, Cg, Cb;
    public int ImageWidth, ImageHeight;
}

/// <summary>
/// 発光の模様 (設計 04 §4.3)。星空・画像は物体の中心から見た方向 (局所座標、正規化済み) で決まる。
/// 星空はハッシュで置いた星と天の川の帯 (見た目のためのモデルで、実在の星表ではない)。
/// </summary>
public static class SkyK
{
    private static uint Hash(uint x)
    {
        x ^= x >> 16; x *= 0x7feb352dU; x ^= x >> 15; x *= 0x846ca68bU; x ^= x >> 16;
        return x;
    }

    private static float U01(uint h) => (h & 0xFFFFFF) / 16777216f;

    /// <summary>星空: 立方体の各面を 256×256 の区画に分け、区画ごとにハッシュで星を置く。天の川は傾いた大円の周りの帯。</summary>
    public static void Stars(float dx, float dy, float dz, out float r, out float g, out float b)
    {
        float ax = MathF.Abs(dx), ay = MathF.Abs(dy), az = MathF.Abs(dz);
        int face; float u, v, m;
        if (ax >= ay && ax >= az) { face = dx > 0 ? 0 : 1; m = ax; u = dz / m; v = dy / m; }
        else if (ay >= az) { face = dy > 0 ? 2 : 3; m = ay; u = dx / m; v = dz / m; }
        else { face = dz > 0 ? 4 : 5; m = az; u = dx / m; v = dy / m; }
        const int N = 256;
        float fu = (u * 0.5f + 0.5f) * N, fv = (v * 0.5f + 0.5f) * N;
        int iu = (int)MathF.Min(N - 1, MathF.Max(0, MathF.Floor(fu))), iv = (int)MathF.Min(N - 1, MathF.Max(0, MathF.Floor(fv)));
        uint h = Hash((uint)(face * N * N + iv * N + iu) * 2654435761U + 12345U);
        // 天の川の帯 (法線 n の大円からの角度)
        float nx = 0.32f, ny = 0.88f, nz = 0.35f;
        float c = dx * nx + dy * ny + dz * nz;
        float band = MathF.Exp(-c * c / 0.02f);
        float wobble = 0.6f + 0.4f * MathF.Sin(dx * 9f + dz * 7f) * MathF.Sin(dy * 11f - dx * 5f);
        r = 0.010f * band * wobble; g = 0.011f * band * wobble; b = 0.014f * band * wobble;
        float density = 0.015f + 0.06f * band;
        if (U01(h) < density)
        {
            uint h2 = Hash(h);
            float su = U01(h2), sv = U01(Hash(h2));
            float du = fu - iu - (0.2f + 0.6f * su), dv = fv - iv - (0.2f + 0.6f * sv);
            float d2 = du * du + dv * dv;
            if (d2 < 0.09f)
            {
                float mag = U01(Hash(h2 + 7U));
                float bright = 0.3f * MathF.Exp(-6f * mag) * (1f - d2 / 0.09f);
                float t = U01(Hash(h2 + 13U));   // 色温度の代わり: 青白〜橙
                r += bright * (0.8f + 0.4f * t); g += bright * 0.95f; b += bright * (1.2f - 0.4f * t);
            }
        }
    }

    /// <summary>正距円筒の画像 (RGB の float、上の行から) を双線形で引く。</summary>
    public static void Image(in GpuSky sky, ArrayView<float> img, float dx, float dy, float dz, out float r, out float g, out float b)
    {
        float u = MathF.Atan2(dx, -dz) / (2f * MathF.PI) + 0.5f;
        float v = MathF.Acos(MathF.Max(-1f, MathF.Min(1f, dy))) / MathF.PI;
        float x = u * sky.ImageWidth - 0.5f, y = v * sky.ImageHeight - 0.5f;
        int x0 = (int)MathF.Floor(x), y0 = (int)MathF.Floor(y);
        float fx = x - x0, fy = y - y0;
        r = g = b = 0;
        for (int k = 0; k < 4; k++)
        {
            int xi = x0 + (k & 1), yi = y0 + (k >> 1);
            float w = ((k & 1) == 1 ? fx : 1f - fx) * ((k >> 1) == 1 ? fy : 1f - fy);
            xi = ((xi % sky.ImageWidth) + sky.ImageWidth) % sky.ImageWidth;
            yi = yi < 0 ? 0 : yi >= sky.ImageHeight ? sky.ImageHeight - 1 : yi;
            int i = (yi * sky.ImageWidth + xi) * 3;
            r += w * img[i]; g += w * img[i + 1]; b += w * img[i + 2];
        }
        r *= sky.Scale; g *= sky.Scale; b *= sky.Scale;
    }
}
