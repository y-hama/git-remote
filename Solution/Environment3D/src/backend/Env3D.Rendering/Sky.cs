using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using ILGPU;

namespace Env3D.Rendering;

/// <summary>カーネルに渡す空の設定。Kind: 0 青空 / 1 星空 / 2 画像 / 3 単色。</summary>
public struct GpuSky
{
    public int Kind;
    public float Scale;
    public float Cr, Cg, Cb;
    public int ImageWidth, ImageHeight;
}

/// <summary>
/// 空 (設計 04 §4)。放射輝度 W/(m²·sr) を返す。CPU (環境光の事前計算) と GPU で同じ関数を使う。
/// 青空は手続き的なグラデーション (地平線より下は暗い地面色)、星空はハッシュで置いた星と天の川の帯。
/// 近似の扱い: 青空・星空は見た目のためのモデルで、大気散乱や実在の星表ではない。
/// </summary>
public static class Sky
{
    /// <summary>青空の基準の放射輝度 (倍率 1 のとき天頂の青が約 0.2×200)。</summary>
    public const float ProceduralScale = 200f;

    private static float Clamp01(float x) => x < 0 ? 0 : x > 1 ? 1 : x;

    public static GpuSky FromSettings(RenderSettingsDocument s, int imageWidth, int imageHeight) => new()
    {
        Kind = s.Sky switch { "stars" => 1, "image" => imageWidth > 0 ? 2 : 3, "color" => 3, _ => 0 },
        Scale = (float)s.SkyIntensity,
        Cr = (float)s.SkyColor.X, Cg = (float)s.SkyColor.Y, Cb = (float)s.SkyColor.Z,
        ImageWidth = imageWidth, ImageHeight = imageHeight,
    };

    /// <summary>画像以外の空 (方向は正規化済み)。</summary>
    public static void Analytic(in GpuSky sky, float dx, float dy, float dz, out float r, out float g, out float b)
    {
        if (sky.Kind == 0)
        {
            if (dy >= 0)
            {
                float sh = MathF.Sqrt(Clamp01(dy));
                r = 0.62f + (0.20f - 0.62f) * sh; g = 0.68f + (0.36f - 0.68f) * sh; b = 0.76f + (0.62f - 0.76f) * sh;
            }
            else
            {
                float k = Clamp01(-dy * 4f);
                r = 0.62f + (0.18f - 0.62f) * k; g = 0.68f + (0.18f - 0.68f) * k; b = 0.76f + (0.19f - 0.76f) * k;
            }
            float s = ProceduralScale * sky.Scale;
            r *= s; g *= s; b *= s;
        }
        else if (sky.Kind == 1)
        {
            Stars(dx, dy, dz, out r, out g, out b);
            r *= sky.Scale; g *= sky.Scale; b *= sky.Scale;
        }
        else
        {
            r = sky.Cr * sky.Scale; g = sky.Cg * sky.Scale; b = sky.Cb * sky.Scale;
        }
    }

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

    /// <summary>
    /// 環境光の立方体 (±X, ±Y, ±Z の 6 方向の法線について、空からの放射照度 / π を RGB で 18 個)。
    /// 拡散面の放射輝度は 反射率 × Σ (法線の成分の 2 乗 × その方向の値) で近似する (遮蔽は考えない)。
    /// 方向は決まった格子で積分するので決定的。
    /// </summary>
    public static float[] AmbientCube(GpuSky sky, float[]? image)
    {
        var cube = new double[18];
        const int Nt = 64, Np = 128;
        for (int i = 0; i < Nt; i++)
        {
            double th = (i + 0.5) / Nt * Math.PI;
            double st = Math.Sin(th), ct = Math.Cos(th);
            double dOmega = st * (Math.PI / Nt) * (2 * Math.PI / Np);
            for (int j = 0; j < Np; j++)
            {
                double ph = (j + 0.5) / Np * 2 * Math.PI;
                float dx = (float)(st * Math.Sin(ph)), dy = (float)ct, dz = (float)(-st * Math.Cos(ph));
                float r, g, b;
                if (sky.Kind == 2 && image is not null) ImageHost(sky, image, dx, dy, dz, out r, out g, out b);
                else Analytic(sky, dx, dy, dz, out r, out g, out b);
                for (int f = 0; f < 6; f++)
                {
                    double c = f switch { 0 => dx, 1 => -dx, 2 => dy, 3 => -dy, 4 => dz, _ => -dz };
                    if (c <= 0) continue;
                    cube[f * 3] += r * c * dOmega / Math.PI;
                    cube[f * 3 + 1] += g * c * dOmega / Math.PI;
                    cube[f * 3 + 2] += b * c * dOmega / Math.PI;
                }
            }
        }
        return cube.Select(x => (float)x).ToArray();
    }

    private static void ImageHost(in GpuSky sky, float[] img, float dx, float dy, float dz, out float r, out float g, out float b)
    {
        float u = MathF.Atan2(dx, -dz) / (2f * MathF.PI) + 0.5f;
        float v = MathF.Acos(Math.Clamp(dy, -1f, 1f)) / MathF.PI;
        int x = Math.Clamp((int)(u * sky.ImageWidth), 0, sky.ImageWidth - 1), y = Math.Clamp((int)(v * sky.ImageHeight), 0, sky.ImageHeight - 1);
        int i = (y * sky.ImageWidth + x) * 3;
        r = img[i] * sky.Scale; g = img[i + 1] * sky.Scale; b = img[i + 2] * sky.Scale;
    }
}

/// <summary>Radiance HDR (.hdr, RGBE) の読み込み。平坦な形式と新しい RLE に対応。</summary>
public static class HdrImage
{
    public static (int Width, int Height, float[] Rgb) Load(string path)
    {
        using var s = File.OpenRead(path);
        return Load(s);
    }

    public static (int Width, int Height, float[] Rgb) Load(Stream s)
    {
        string ReadLine()
        {
            var sb = new System.Text.StringBuilder();
            int c;
            while ((c = s.ReadByte()) >= 0 && c != '\n') sb.Append((char)c);
            if (c < 0 && sb.Length == 0) throw new InvalidDataException("HDR のヘッダが途中で終わっています");
            return sb.ToString();
        }
        string first = ReadLine();
        if (!first.StartsWith("#?")) throw new InvalidDataException("Radiance HDR ではありません");
        while (true)
        {
            string line = ReadLine();
            if (line.Length == 0) break;
            if (line.StartsWith("FORMAT=") && line != "FORMAT=32-bit_rle_rgbe") throw new InvalidDataException($"未対応の形式: {line}");
        }
        var res = ReadLine().Split(' ', StringSplitOptions.RemoveEmptyEntries);
        if (res.Length != 4 || res[0] != "-Y" || res[2] != "+X") throw new InvalidDataException("未対応の画像の向き (-Y H +X W のみ)");
        int h = int.Parse(res[1]), w = int.Parse(res[3]);
        if (w <= 0 || h <= 0 || (long)w * h > 64L * 1024 * 1024) throw new InvalidDataException("画像の大きさが正しくありません");
        var rgb = new float[w * h * 3];
        var scan = new byte[w * 4];
        for (int y = 0; y < h; y++)
        {
            ReadScanline(s, scan, w);
            for (int x = 0; x < w; x++)
            {
                int e = scan[x * 4 + 3];
                float f = e == 0 ? 0 : MathF.ScaleB(1f, e - 136);
                rgb[(y * w + x) * 3] = scan[x * 4] * f;
                rgb[(y * w + x) * 3 + 1] = scan[x * 4 + 1] * f;
                rgb[(y * w + x) * 3 + 2] = scan[x * 4 + 2] * f;
            }
        }
        return (w, h, rgb);
    }

    private static int Byte(Stream s) => s.ReadByte() is int b and >= 0 ? b : throw new InvalidDataException("HDR の画素が途中で終わっています");

    private static void ReadScanline(Stream s, byte[] scan, int w)
    {
        int a = Byte(s), b = Byte(s), c = Byte(s), d = Byte(s);
        if (w < 8 || w > 0x7fff || a != 2 || b != 2 || (c & 0x80) != 0)
        {
            // 平坦な形式
            scan[0] = (byte)a; scan[1] = (byte)b; scan[2] = (byte)c; scan[3] = (byte)d;
            for (int i = 4; i < w * 4; i++) scan[i] = (byte)Byte(s);
            return;
        }
        if ((c << 8 | d) != w) throw new InvalidDataException("HDR の走査線の幅が違います");
        for (int ch = 0; ch < 4; ch++)
        {
            int x = 0;
            while (x < w)
            {
                int n = Byte(s);
                if (n > 128)
                {
                    n -= 128;
                    if (x + n > w) throw new InvalidDataException("HDR の圧縮が壊れています");
                    byte v = (byte)Byte(s);
                    for (int k = 0; k < n; k++) scan[(x++) * 4 + ch] = v;
                }
                else
                {
                    if (n == 0 || x + n > w) throw new InvalidDataException("HDR の圧縮が壊れています");
                    for (int k = 0; k < n; k++) scan[(x++) * 4 + ch] = (byte)Byte(s);
                }
            }
        }
    }
}
