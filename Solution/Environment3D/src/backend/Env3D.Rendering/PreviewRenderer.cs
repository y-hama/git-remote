using System.Diagnostics;
using System.Runtime.InteropServices;
using Env3D.Core.Mathematics;
using ILGPU;
using ILGPU.Runtime;

namespace Env3D.Rendering;

/// <summary>カーネルに渡すカメラ (単精度、カメラ中心座標)。</summary>
public struct PreviewParams
{
    public float Rx, Ry, Rz, Ux, Uy, Uz, Fx, Fy, Fz;
    public float CamX, CamY, CamZ;
    public float TanHalf, Aspect;
    public int Width, Height;
}

/// <summary>
/// S02 の仮の描画器 (設計 02 §6)。1 画素 1 光線で、床 (無限平面 y=0 と 1m/10m の格子)・座標軸・空を描く。単精度。
/// 近似の扱い: 確認用の表示であり物理量を描かないため、近似の登録はしない。S04 でレイトレーサに置き換える。
/// </summary>
public sealed class PreviewRenderer : IRenderer
{
    private readonly Accelerator _accel;
    private readonly Action<Index1D, ArrayView<uint>, PreviewParams> _kernel;
    private MemoryBuffer1D<uint, Stride1D.Dense>? _buffer;
    private uint[] _host = [];

    public PreviewRenderer(Accelerator accel)
    {
        _accel = accel;
        _kernel = accel.LoadAutoGroupedStreamKernel<Index1D, ArrayView<uint>, PreviewParams>(Kernel);
    }

    public RenderCapabilities Capabilities => new("preview", SupportsDouble: false);

    /// <summary>直前の描画にかかった時間 (ミリ秒)。</summary>
    public float LastRenderMs { get; private set; }

    public static PreviewParams MakeParams(in RenderRequest req)
    {
        var c = req.Camera;
        Vec3d r = c.Right, u = c.Up, f = c.Forward;
        return new PreviewParams
        {
            Rx = (float)r.X, Ry = (float)r.Y, Rz = (float)r.Z,
            Ux = (float)u.X, Uy = (float)u.Y, Uz = (float)u.Z,
            Fx = (float)f.X, Fy = (float)f.Y, Fz = (float)f.Z,
            CamX = (float)c.Position.X, CamY = (float)c.Position.Y, CamZ = (float)c.Position.Z,
            TanHalf = (float)Math.Tan(c.FovYDeg * Math.PI / 360.0),
            Aspect = (float)req.Width / req.Height,
            Width = req.Width, Height = req.Height,
        };
    }

    public void Render(in RenderRequest req, RenderView view, FrameBuffer target)
    {
        if (target.Width != req.Width || target.Height != req.Height) throw new ArgumentException("解像度がバッファと違います");
        var sw = Stopwatch.StartNew();
        int n = req.Width * req.Height;
        if (_buffer is null || _buffer.Length != n)
        {
            _buffer?.Dispose();
            _buffer = _accel.Allocate1D<uint>(n);
            _host = new uint[n];
        }
        _kernel(n, _buffer.View, MakeParams(req));
        _buffer.CopyToCPU(_host);
        MemoryMarshal.AsBytes(_host.AsSpan()).CopyTo(target.Pixels);
        LastRenderMs = (float)sw.Elapsed.TotalMilliseconds;
    }

    private static float Clamp01(float x) => x < 0 ? 0 : x > 1 ? 1 : x;
    private static float Frac(float x) => x - MathF.Floor(x);

    /// <summary>格子線の濃さ (0〜1)。座標 a の間隔 spacing の線からの距離を、画素の幅 w で割って決める。</summary>
    private static float GridLine(float a, float spacing, float w)
    {
        float s = a / spacing;
        float d = MathF.Abs(Frac(s + 0.5f) - 0.5f) * spacing;
        return 1f - Clamp01(d / w);
    }

    private static uint Pack(float r, float g, float b)
    {
        uint R = (uint)(Clamp01(r) * 255f + 0.5f), G = (uint)(Clamp01(g) * 255f + 0.5f), B = (uint)(Clamp01(b) * 255f + 0.5f);
        return R | (G << 8) | (B << 16) | (255u << 24);
    }

    private static void Kernel(Index1D index, ArrayView<uint> output, PreviewParams p)
    {
        int x = index % p.Width, y = index / p.Width;
        float sx = ((x + 0.5f) / p.Width * 2f - 1f) * p.TanHalf * p.Aspect;
        float sy = (1f - (y + 0.5f) / p.Height * 2f) * p.TanHalf;
        // 正規化前の方向 D = F + sx R + sy U (床の交点の微分に使う)
        float Dx = p.Fx + sx * p.Rx + sy * p.Ux;
        float Dy = p.Fy + sx * p.Ry + sy * p.Uy;
        float Dz = p.Fz + sx * p.Rz + sy * p.Uz;
        float inv = 1f / MathF.Sqrt(Dx * Dx + Dy * Dy + Dz * Dz);
        float dx = Dx * inv, dy = Dy * inv, dz = Dz * inv;
        float pixel = 2f * p.TanHalf / p.Height;   // 画素 1 つ分の sx, sy の増分

        // 空: 地平線から天頂へのグラデーション
        float h = Clamp01(dy);
        float r = 0.62f + (0.20f - 0.62f) * MathF.Sqrt(h);
        float g = 0.68f + (0.36f - 0.68f) * MathF.Sqrt(h);
        float b = 0.76f + (0.62f - 0.76f) * MathF.Sqrt(h);
        if (dy < 0) { r = 0.30f; g = 0.31f; b = 0.33f; }
        float hitT = float.PositiveInfinity;

        // 床 (y = 0)
        if (Dy * p.CamY < 0)
        {
            float tu = -p.CamY / Dy;            // D に対する交点のパラメータ
            hitT = tu / inv;                     // 正規化した方向での距離
            float wx = p.CamX + tu * Dx, wz = p.CamZ + tu * Dz;
            // 交点の画面上の微分: dP/dsx = tu (R - D R.y/D.y), dP/dsy = tu (U - D U.y/D.y)
            float ax_ = tu * (p.Rx - Dx * p.Ry / Dy), az_ = tu * (p.Rz - Dz * p.Ry / Dy);
            float bx_ = tu * (p.Ux - Dx * p.Uy / Dy), bz_ = tu * (p.Uz - Dz * p.Uy / Dy);
            float footX = pixel * (MathF.Abs(ax_) + MathF.Abs(bx_));   // 1 画素あたりの x の変化
            float footZ = pixel * (MathF.Abs(az_) + MathF.Abs(bz_));   // 1 画素あたりの z の変化
            // x = 一定の線は x 方向の幅、z = 一定の線は z 方向の幅で描く。線が画素より細かくなったら薄める
            float minor = GridLine(wx, 1f, footX) * Clamp01(1.5f - footX * 4f) + GridLine(wz, 1f, footZ) * Clamp01(1.5f - footZ * 4f);
            float major = GridLine(wx, 10f, 1.5f * footX) * Clamp01(1.5f - footX * 0.4f) + GridLine(wz, 10f, 1.5f * footZ) * Clamp01(1.5f - footZ * 0.4f);
            float c = 0.32f + 0.10f * Clamp01(minor) + 0.18f * Clamp01(major);
            float fr = c, fg = c, fb = c + 0.01f;
            // X 軸 (z = 0) は赤、Z 軸 (x = 0) は青。遠方で画素より細くなれば薄める
            float ax = (1f - Clamp01(MathF.Abs(wz) / (1.5f * footZ))) * Clamp01(2f - footZ * 0.05f);
            float az = (1f - Clamp01(MathF.Abs(wx) / (1.5f * footX))) * Clamp01(2f - footX * 0.05f);
            fr = fr + (0.85f - fr) * ax; fg = fg + (0.25f - fg) * ax; fb = fb + (0.25f - fb) * ax;
            fr = fr + (0.25f - fr) * az; fg = fg + (0.40f - fg) * az; fb = fb + (0.90f - fb) * az;
            // 遠方は空の地平線の色に溶かす
            float fog = 1f - MathF.Exp(-hitT / 400f);
            r = fr + (0.62f - fr) * fog; g = fg + (0.68f - fg) * fog; b = fb + (0.76f - fb) * fog;
        }

        // Y 軸 (原点を通る鉛直線) は緑。光線と直線の最接近点で判定
        float qx = -p.CamX, qz = -p.CamZ;
        float dxz2 = dx * dx + dz * dz;
        if (dxz2 > 1e-12f)
        {
            float s = (qx * dx + qz * dz) / dxz2;
            if (s > 0 && s < hitT)
            {
                float ex = qx - s * dx, ez = qz - s * dz;
                float dist = MathF.Sqrt(ex * ex + ez * ez);
                float yAt = p.CamY + s * dy;
                float wdt = 1.5f * s * pixel;
                if (yAt >= 0 && dist < wdt)
                {
                    float a = 1f - dist / wdt;
                    r = r + (0.30f - r) * a; g = g + (0.85f - g) * a; b = b + (0.30f - b) * a;
                }
            }
        }
        output[index] = Pack(r, g, b);
    }

    public void Dispose() => _buffer?.Dispose();
}
