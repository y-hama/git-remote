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
    public int PrimCount;
}

/// <summary>
/// S02 の仮の描画器 (設計 02 §6) に S03 で形状を加えたもの (設計 03 §3)。1 画素 1 光線で、床 (y=0 と 1m/10m の格子)・座標軸・空・形状 (総当たり、ランバート) を描く。単精度。
/// 近似の扱い: 確認用の表示であり物理量を描かないため、近似の登録はしない。S04 でレイトレーサに置き換える。
/// </summary>
public sealed class PreviewRenderer : IRenderer
{
    private readonly Accelerator _accel;
    private readonly Action<Index1D, ArrayView<uint>, PreviewParams, ArrayView<GpuPrim>, ArrayView<float>> _kernel;
    private MemoryBuffer1D<uint, Stride1D.Dense>? _buffer;
    private MemoryBuffer1D<GpuPrim, Stride1D.Dense>? _prims;
    private MemoryBuffer1D<float, Stride1D.Dense>? _tris;
    private long _uploadedScene = -1;
    private Vec3d _uploadedCamera;
    private IReadOnlyList<RenderPrimitive>? _uploadedList;
    private uint[] _host = [];

    public PreviewRenderer(Accelerator accel)
    {
        _accel = accel;
        _kernel = accel.LoadAutoGroupedStreamKernel<Index1D, ArrayView<uint>, PreviewParams, ArrayView<GpuPrim>, ArrayView<float>>(Kernel);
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
        Upload(view, req.Camera.Position);
        var pp = MakeParams(req);
        pp.PrimCount = view.Primitives.Count;
        _kernel(n, _buffer.View, pp, _prims!.View, _tris!.View);
        _buffer.CopyToCPU(_host);
        MemoryMarshal.AsBytes(_host.AsSpan()).CopyTo(target.Pixels);
        LastRenderMs = (float)sw.Elapsed.TotalMilliseconds;
    }

    /// <summary>形状を転送する。シーンの版かカメラ位置が変わったときだけ (中心はカメラ相対で持つため)。</summary>
    private void Upload(RenderView view, Vec3d camera)
    {
        if (_prims is not null && view.SceneVersion == _uploadedScene && ReferenceEquals(view.Primitives, _uploadedList) && camera == _uploadedCamera) return;
        var (prims, tris) = PreviewShapes.Pack(view.Primitives, camera);
        if (prims.Length == 0) prims = new GpuPrim[1];
        if (_prims is null || _prims.Length != prims.Length) { _prims?.Dispose(); _prims = _accel.Allocate1D<GpuPrim>(prims.Length); }
        if (_tris is null || _tris.Length != tris.Length) { _tris?.Dispose(); _tris = _accel.Allocate1D<float>(tris.Length); }
        _prims.CopyFromCPU(prims);
        _tris.CopyFromCPU(tris);
        _uploadedScene = view.SceneVersion;
        _uploadedList = view.Primitives;
        _uploadedCamera = camera;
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

    private static void Kernel(Index1D index, ArrayView<uint> output, PreviewParams p, ArrayView<GpuPrim> prims, ArrayView<float> tris)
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
        float gr = 0, gg = 0, gb = 0;   // 格子線と軸による床の色の変化分 (床と重なる平面の形状にも描く)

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
            gr = fr - 0.32f; gg = fg - 0.32f; gb = fb - 0.33f;
            // 遠方は空の地平線の色に溶かす
            float fog = 1f - MathF.Exp(-hitT / 400f);
            r = fr + (0.62f - fr) * fog; g = fg + (0.68f - fg) * fog; b = fb + (0.76f - fb) * fog;
        }

        // 形状: 総当たりで最も近いものを探す。床の格子と同じ距離なら形状を優先する
        float bestT = hitT * 1.0001f;
        int bestI = -1;
        float bnx = 0, bny = 0, bnz = 0;
        for (int i = 0; i < p.PrimCount; i++)
        {
            var q = prims[i];
            // 局所空間へ: o = M (0 - C) / s, d = M dir / s
            float ox = -(q.M00 * q.Cx + q.M01 * q.Cy + q.M02 * q.Cz) * q.Isx;
            float oy = -(q.M10 * q.Cx + q.M11 * q.Cy + q.M12 * q.Cz) * q.Isy;
            float oz = -(q.M20 * q.Cx + q.M21 * q.Cy + q.M22 * q.Cz) * q.Isz;
            float ldx = (q.M00 * dx + q.M01 * dy + q.M02 * dz) * q.Isx;
            float ldy = (q.M10 * dx + q.M11 * dy + q.M12 * dz) * q.Isy;
            float ldz = (q.M20 * dx + q.M21 * dy + q.M22 * dz) * q.Isz;
            PrimHit hh;
            if (q.Kind == 0) hh = PreviewShapes.Sphere(ox, oy, oz, ldx, ldy, ldz, q.Radius);
            else if (q.Kind == 1) hh = PreviewShapes.Box(ox, oy, oz, ldx, ldy, ldz, q.Hx, q.Hy, q.Hz);
            else if (q.Kind == 2) hh = PreviewShapes.Cylinder(ox, oy, oz, ldx, ldy, ldz, q.Radius, q.HalfHeight, false);
            else if (q.Kind == 3) hh = PreviewShapes.Cylinder(ox, oy, oz, ldx, ldy, ldz, q.Radius, q.HalfHeight, true);
            else if (q.Kind == 4) hh = PreviewShapes.Plane(oy, ldy);
            else
            {
                hh = PrimHit.Miss;
                for (int k = 0; k < q.TriCount; k++)
                {
                    int b0 = (q.TriStart + k) * 9;
                    var th = PreviewShapes.Triangle(ox, oy, oz, ldx, ldy, ldz,
                        tris[b0], tris[b0 + 1], tris[b0 + 2], tris[b0 + 3], tris[b0 + 4], tris[b0 + 5], tris[b0 + 6], tris[b0 + 7], tris[b0 + 8]);
                    if (th.T < hh.T) hh = th;
                }
            }
            if (hh.T < bestT)
            {
                bestT = hh.T; bestI = i;
                // 法線を世界へ: R (n / s)、R の列 = M の行
                float vx = hh.Nx * q.Isx, vy = hh.Ny * q.Isy, vz = hh.Nz * q.Isz;
                bnx = q.M00 * vx + q.M10 * vy + q.M20 * vz;
                bny = q.M01 * vx + q.M11 * vy + q.M21 * vz;
                bnz = q.M02 * vx + q.M12 * vy + q.M22 * vz;
            }
        }
        if (bestI >= 0)
        {
            var q = prims[bestI];
            float nl = MathF.Sqrt(bnx * bnx + bny * bny + bnz * bnz);
            if (nl > 0) { bnx /= nl; bny /= nl; bnz /= nl; }
            if (bnx * dx + bny * dy + bnz * dz > 0) { bnx = -bnx; bny = -bny; bnz = -bnz; }   // 視線側へ向ける
            // 平行光 1 つ + 環境光 (ランバート)
            float lam = bnx * 0.4242641f + bny * 0.8485281f + bnz * 0.3181981f;
            float k = 0.25f + 0.75f * (lam > 0 ? lam : 0);
            float sr = q.Cr * k, sg = q.Cg * k, sb = q.Cb * k;
            // 床 (y=0) と重なる面 (地面の平面など) にも格子を描く
            if (MathF.Abs(bestT - hitT) <= 1e-3f * hitT) { sr += gr; sg += gg; sb += gb; }
            float fog = 1f - MathF.Exp(-bestT / 400f);
            r = sr + (0.62f - sr) * fog; g = sg + (0.68f - sg) * fog; b = sb + (0.76f - sb) * fog;
        }
        if (bestI >= 0) hitT = bestT;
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

    public void Dispose()
    {
        _buffer?.Dispose();
        _prims?.Dispose();
        _tris?.Dispose();
    }
}
