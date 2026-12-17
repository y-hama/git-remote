using System.Diagnostics;
using System.Runtime.InteropServices;
using Env3D.Core.Mathematics;
using Env3D.Geometry.Bvh;
using ILGPU;
using ILGPU.Runtime;

namespace Env3D.Rendering;

/// <summary>レイトレーサの表示設定。</summary>
public struct RtSettings
{
    /// <summary>格子 (y=0) と座標軸を重ねて描く。物体ではなく表示の補助 (光や影には関わらない)。</summary>
    public int ShowGrid;
    /// <summary>反射・屈折を追う最大の回数 (リアルタイムは 2)。</summary>
    public int MaxBounces;
    /// <summary>1 なら ACES のトーンマッピング、0 なら切り詰めるだけ。</summary>
    public int ToneMap;
}

/// <summary>カーネルに渡す光源 (カメラ相対、単精度)。Kind は LightKind。R,G,B は色 × 強さ (平行光: 放射照度、点・スポット・球: 放射強度 W/sr)。</summary>
public struct GpuLight
{
    public int Kind;
    public float Px, Py, Pz, Dx, Dy, Dz;
    public float R, G, B;
    public float CosInner, CosOuter, Radius, SunRadiance, CosSun;
}

/// <summary>カーネルに渡す光源・空・露出。</summary>
public struct RtEnvData
{
    public ArrayView<GpuLight> Lights;
    public int LightCount;
    public GpuSky Sky;
    /// <summary>環境光の立方体 (18 個、Sky.AmbientCube)。</summary>
    public ArrayView<float> Ambient;
    public ArrayView<float> SkyImage;
    /// <summary>画面の値 = 放射輝度 × ExposureScale。</summary>
    public float ExposureScale;
}

/// <summary>交差の結果 (カメラ相対の世界座標)。</summary>
public struct RtHit
{
    public float T;
    public int Prim;
    /// <summary>形状の外向きの法線 (正規化済み)。</summary>
    public float Nx, Ny, Nz;
    /// <summary>当たった点と、当たった時点の光線の向き。</summary>
    public float Px, Py, Pz, Dx, Dy, Dz;
}

/// <summary>反射・屈折で追う光線 (重み付き)。</summary>
public struct RtPending
{
    public float Ox, Oy, Oz, Dx, Dy, Dz, Wr, Wg, Wb;
    public int Depth;
}

/// <summary>
/// リアルタイム用のレイトレーサ (設計 04 §1 の「動いている時」)。1 画素 1 光線で、直接光 (影あり) と
/// 鏡面反射・屈折を最大 2 回追う。乱数を使わないのでノイズがなく、結果は決定的。単精度・カメラ中心座標。
/// 形状は TLAS (GPU の LBVH) とメッシュの BLAS (CPU の SAH) で探す。光線の進み方は TProp で差し替える (§6)。
/// 光源・空は S04-T03 までの仮 (平行光 1 つ + 環境光、単純な空)。
/// </summary>
public sealed partial class RayTracer : IProgressiveRenderer
{
    private readonly Accelerator _accel;
    private readonly GpuLbvh _lbvh;
    private readonly Action<AcceleratorStream, Index1D, ArrayView<float>, PreviewParams, RtSettings, RtSceneData, RtEnvData, ArrayView<RtPending>> _kernel;
    private readonly Action<AcceleratorStream, Index1D, ArrayView<float>, ArrayView<float>, ArrayView<uint>, PreviewParams, RtSettings, float> _display;
    private readonly Action<AcceleratorStream, Index1D, ArrayView<float>, PreviewParams, RtSettings, RtSceneData, RtEnvData, int> _path;
    private MemoryBuffer1D<float, Stride1D.Dense>? _accum;
    private readonly Action<AcceleratorStream, Index1D, ArrayView<float>, ArrayView<float>, int, float> _rows_kernel;
    private object? _staticKey;
    private int _samples;
    private MemoryBuffer1D<float, Stride1D.Dense>? _linear;
    private readonly List<IDisposable> _envBuffers = [];
    private RtEnvData _env;
    private RenderEnvironment? _uploadedEnv;
    private Vec3d _envCamera;
    private (string? Path, int W, int H, float[] Rgb)? _skyImage;
    private readonly Action<AcceleratorStream, Index1D, PreviewParams, RtSceneData, ArrayView<float>, ArrayView<float>, int> _probe;
    private MemoryBuffer1D<uint, Stride1D.Dense>? _buffer;
    private MemoryBuffer1D<RtPending, Stride1D.Dense>? _pending;
    private uint[] _host = [];
    private readonly List<IDisposable> _sceneBuffers = [];
    private RtSceneData _scene;
    private long _uploadedScene = -1;
    private Vec3d _uploadedCamera;
    private IReadOnlyList<RenderPrimitive>? _uploadedList;

    /// <summary>1 画素あたりの反射・屈折の待ち行列の大きさ (最大 2 回で枝分かれしても足りる数)。</summary>
    public const int PendingPerPixel = 8;

    public RtSettings Settings = new() { ShowGrid = 1, MaxBounces = 2 };

    public RayTracer(Accelerator accel)
    {
        _accel = accel;
        _lbvh = new GpuLbvh(accel);
        _kernel = accel.LoadAutoGroupedKernel<Index1D, ArrayView<float>, PreviewParams, RtSettings, RtSceneData, RtEnvData, ArrayView<RtPending>>(Kernel<FlatPropagator>);
        _display = accel.LoadAutoGroupedKernel<Index1D, ArrayView<float>, ArrayView<float>, ArrayView<uint>, PreviewParams, RtSettings, float>(DisplayKernel);
        _rows_kernel = accel.LoadAutoGroupedKernel<Index1D, ArrayView<float>, ArrayView<float>, int, float>(LogLumRowsKernel);
        _path = accel.LoadAutoGroupedKernel<Index1D, ArrayView<float>, PreviewParams, RtSettings, RtSceneData, RtEnvData, int>(PathKernel<FlatPropagator>);
        _probe = accel.LoadAutoGroupedKernel<Index1D, PreviewParams, RtSceneData, ArrayView<float>, ArrayView<float>, int>(ProbeKernel<FlatPropagator>);
    }

    public RenderCapabilities Capabilities => new("raytracer", SupportsDouble: false);
    public float LastRenderMs { get; private set; }

    /// <summary>直前に使った環境光の立方体 (検証用)。</summary>
    public float[] LastAmbient { get; private set; } = new float[18];

    /// <summary>静止時にパストレースへ切り替える (false なら常にリアルタイム)。</summary>
    public bool Progressive { get; set; } = true;
    /// <summary>静止時に足す標本の上限 (画素あたり)。</summary>
    public int MaxSamples { get; set; } = 1024;
    /// <summary>パストレースの最大の反射回数 (設計 §7 の既定 8)。</summary>
    public int PathBounces { get; set; } = 8;
    /// <summary>この標本数に達するまではリアルタイムの絵を見せる (1 標本の粗い絵で点滅しないように)。</summary>
    public int ShowPathAfter { get; set; } = 4;
    /// <summary>今の静止状態で足した標本数 (0 ならリアルタイム)。</summary>
    public int Samples => _samples;

    /// <summary>静止していて、まだ標本を足せるなら true (描画ループが描き続ける)。</summary>
    public bool WantsMoreFrames => Progressive && _staticKey is not null && _samples < MaxSamples;

    public void Render(in RenderRequest req, RenderView view, FrameBuffer target)
    {
        if (target.Width != req.Width || target.Height != req.Height) throw new ArgumentException("解像度がバッファと違います");
        var sw = Stopwatch.StartNew();
        int n = req.Width * req.Height;
        // 静止の判定: カメラ・解像度・物理のステップ・シーン・描画の環境がすべて前回と同じ
        var key = (req.Camera, req.Width, req.Height, view.Step, view.SceneVersion, view.Env, view.Primitives);
        bool still = Progressive && key.Equals(_staticKey);
        var set = Settings;
        if (!view.Env.Settings.ShowGrid) set.ShowGrid = 0;
        set.ToneMap = view.Env.Settings.ToneMapping == "none" ? 0 : 1;
        bool auto = view.Env.Settings.AutoExposure;
        var s = _accel.DefaultStream;
        PreviewParams pp;
        if (!still)
        {
            pp = TraceFrame(req, view);
            _staticKey = key;
            _samples = 0;
            if (_accum is null || _accum.Length != (long)n * 3) { _accum?.Dispose(); _accum = _accel.Allocate1D<float>((long)n * 3); }
            _accum.MemSetToZero(s);
            _display(s, n, _linear!.View, _linear.View, _buffer!.View, pp, set, auto ? AutoScale(_linear.View, req.Width, req.Height, 1f) : _env.ExposureScale);
        }
        else
        {
            pp = PreviewRenderer.MakeParams(req);
            var ps = set; ps.MaxBounces = PathBounces;
            _path(s, n, _accum!.View, pp, ps, _scene, _env, _samples);
            _samples++;
            if (_samples >= ShowPathAfter)
                _display(s, n, _accum.View, _linear!.View, _buffer!.View, pp, set, auto ? AutoScale(_accum.View, req.Width, req.Height, 1f / _samples) / _samples : _env.ExposureScale / _samples);
            else _display(s, n, _linear!.View, _linear.View, _buffer!.View, pp, set, auto ? AutoScale(_linear.View, req.Width, req.Height, 1f) : _env.ExposureScale);
        }
        s.Synchronize();
        _buffer.CopyToCPU(_host);
        MemoryMarshal.AsBytes(_host.AsSpan()).CopyTo(target.Pixels);
        LastRenderMs = (float)sw.Elapsed.TotalMilliseconds;
    }

    private MemoryBuffer1D<float, Stride1D.Dense>? _rows;

    /// <summary>直前の自動露出の倍率 (検証用)。</summary>
    public float LastAutoScale { get; private set; }

    /// <summary>
    /// 自動露出: 画面の輝度の対数平均 (幾何平均) が 0.18 (中間の灰色) になる倍率。行ごとの和を GPU で求め、ホストで平均する (決定的)。
    /// color は放射輝度 × scale として読む。
    /// </summary>
    private float AutoScale(ArrayView<float> color, int w, int h, float scale)
    {
        if (_rows is null || _rows.Length != 2 * h) { _rows?.Dispose(); _rows = _accel.Allocate1D<float>(2 * h); }
        _rows_kernel(_accel.DefaultStream, h, color, _rows.View, w, scale);
        _accel.DefaultStream.Synchronize();
        var rows = _rows.GetAsArray1D();
        double sum = 0, count = 0;
        for (int i = 0; i < h; i++) { sum += rows[2 * i]; count += rows[2 * i + 1]; }
        // 光の来ない画素 (何もない空間の黒) は平均に入れない。全部黒なら倍率 1
        LastAutoScale = count > 0 ? (float)(0.18 / Math.Exp(sum / count)) : 1f;
        return LastAutoScale;
    }

    /// <summary>行ごとに、明るさのある画素の輝度の対数の和と個数。</summary>
    private static void LogLumRowsKernel(Index1D row, ArrayView<float> color, ArrayView<float> rows, int w, float scale)
    {
        float sum = 0, count = 0;
        for (int x = 0; x < w; x++)
        {
            int i = (row * w + x) * 3;
            float lum = (0.2126f * color[i] + 0.7152f * color[i + 1] + 0.0722f * color[i + 2]) * scale;
            if (lum > 1e-20f) { sum += MathF.Log(lum); count += 1f; }
        }
        rows[2 * row] = sum;
        rows[2 * row + 1] = count;
    }

    /// <summary>パストレースで samples 個の標本を足した平均の放射輝度 (RGB を画素ごとに 3 個)。検証・高解像度出力用。</summary>
    public float[] RenderPath(in RenderRequest req, RenderView view, int samples, int bounces = 8)
    {
        int n = req.Width * req.Height;
        var pp = TraceFrame(req, view);
        _staticKey = null;
        using var acc = _accel.Allocate1D<float>((long)n * 3);
        acc.MemSetToZero();
        var set = Settings; set.MaxBounces = bounces;
        for (int i = 0; i < samples; i++) _path(_accel.DefaultStream, n, acc.View, pp, set, _scene, _env, i);
        _accel.DefaultStream.Synchronize();
        var r = acc.GetAsArray1D();
        for (int i = 0; i < r.Length; i++) r[i] /= samples;
        return r;
    }

    /// <summary>リニアな放射輝度 (W/(m²·sr)、RGB を画素ごとに 3 個、上の行から) を返す (検証・出力用)。</summary>
    public float[] RenderLinear(in RenderRequest req, RenderView view)
    {
        TraceFrame(req, view);
        var all = _linear!.GetAsArray1D();
        return all[..(req.Width * req.Height * 3)];
    }

    private PreviewParams TraceFrame(in RenderRequest req, RenderView view)
    {
        int n = req.Width * req.Height;
        if (_buffer is null || _buffer.Length != n)
        {
            _buffer?.Dispose(); _pending?.Dispose(); _linear?.Dispose();
            _buffer = _accel.Allocate1D<uint>(n);
            _pending = _accel.Allocate1D<RtPending>((long)n * PendingPerPixel);
            _linear = _accel.Allocate1D<float>((long)n * 4);
            _host = new uint[n];
        }
        Upload(view, req.Camera.Position);
        UploadEnv(view.Env, req.Camera.Position);
        var pp = PreviewRenderer.MakeParams(req);
        var s = _accel.DefaultStream;
        _kernel(s, n, _linear!.View, pp, Settings, _scene, _env, _pending!.View);
        s.Synchronize();
        return pp;
    }

    /// <summary>光源と空を転送する (環境が変わったか、カメラが動いたとき)。</summary>
    private void UploadEnv(RenderEnvironment env, Vec3d camera)
    {
        if (ReferenceEquals(env, _uploadedEnv) && camera == _envCamera && _envBuffers.Count > 0) return;
        bool skyChanged = !ReferenceEquals(env, _uploadedEnv);
        var lights = new GpuLight[Math.Max(1, env.Lights.Count)];
        for (int i = 0; i < env.Lights.Count; i++) lights[i] = ToGpu(env.Lights[i], camera);
        var st = env.Settings;
        int iw = 0, ih = 0;
        float[] img = new float[3];
        if (st.Sky == "image" && !string.IsNullOrEmpty(st.SkyImage))
        {
            string path = Path.GetFullPath(Path.Combine(env.SceneDirectory ?? Environment.CurrentDirectory, st.SkyImage));
            if (_skyImage?.Path != path)
            {
                try { var (w, h, rgb) = HdrImage.Load(path); _skyImage = (path, w, h, rgb); }
                catch (Exception ex) when (ex is IOException or InvalidDataException or UnauthorizedAccessException or FormatException)
                {
                    _skyImage = (path, 0, 0, new float[3]);
                    SkyError?.Invoke($"空の画像を読めません ({st.SkyImage}): {ex.Message}");
                }
            }
            (iw, ih, img) = (_skyImage.Value.W, _skyImage.Value.H, _skyImage.Value.Rgb);
        }
        var sky = Sky.FromSettings(st, iw, ih);
        float[] ambient = skyChanged || _envBuffers.Count == 0 ? Sky.AmbientCube(sky, iw > 0 ? img : null) : LastAmbient;
        foreach (var b in _envBuffers) b.Dispose();
        _envBuffers.Clear();
        T Keep<T>(T b) where T : IDisposable { _envBuffers.Add(b); return b; }
        _env = new RtEnvData
        {
            Lights = Keep(_accel.Allocate1D(lights)).View,
            LightCount = env.Lights.Count,
            Sky = sky,
            Ambient = Keep(_accel.Allocate1D(ambient)).View,
            SkyImage = Keep(_accel.Allocate1D(img)).View,
            ExposureScale = (float)(1.0 / (1.2 * Math.Pow(2, st.ExposureEv))),
        };
        LastAmbient = ambient;
        _uploadedEnv = env;
        _envCamera = camera;
    }

    /// <summary>空の画像が読めないときの通知。</summary>
    public event Action<string>? SkyError;

    public static GpuLight ToGpu(RenderLight l, Vec3d camera)
    {
        var p = l.Position - camera;
        var g = new GpuLight
        {
            Kind = (int)l.Kind,
            Px = (float)p.X, Py = (float)p.Y, Pz = (float)p.Z,
            Dx = (float)l.Direction.X, Dy = (float)l.Direction.Y, Dz = (float)l.Direction.Z,
            Radius = (float)l.Radius,
            CosInner = (float)Math.Cos(Math.Min(l.InnerAngleDeg, l.OuterAngleDeg) * Math.PI / 180),
            CosOuter = (float)Math.Cos(l.OuterAngleDeg * Math.PI / 180),
        };
        double k = l.Kind switch
        {
            LightKind.Directional => l.Irradiance,
            LightKind.Point or LightKind.Spot => l.Power / (4 * Math.PI),
            _ => l.Radiance * Math.PI * l.Radius * l.Radius,   // 球の面光源を遠くから見た放射強度
        };
        g.R = (float)(l.Color.X * k); g.G = (float)(l.Color.Y * k); g.B = (float)(l.Color.Z * k);
        if (l.Kind == LightKind.Directional)
        {
            // 太陽の円盤: 放射照度 E を角半径 θ の円盤に配った放射輝度 E / (π θ²)
            double th = Math.Max(l.AngularRadiusDeg, 1e-3) * Math.PI / 180;
            g.SunRadiance = (float)(1.0 / (Math.PI * th * th));
            g.CosSun = (float)Math.Cos(th);
        }
        return g;
    }

    /// <summary>
    /// 検証用: 光線 (カメラ相対) を透過の枝だけで追い、当たった点と進んだ後の向きを順に返す (V04-3)。
    /// 戻り値の各要素は (点, その点を出た後の向き)。
    /// </summary>
    public List<(Vec3d Point, Vec3d Direction)> Probe(RenderView view, Vec3d camera, Vec3d origin, Vec3d direction, int maxEvents = 8)
    {
        Upload(view, camera);
        using var input = _accel.Allocate1D(new float[] { (float)origin.X, (float)origin.Y, (float)origin.Z, (float)direction.X, (float)direction.Y, (float)direction.Z });
        using var output = _accel.Allocate1D<float>(1 + maxEvents * 6);
        _probe(_accel.DefaultStream, 1, default, _scene, input.View, output.View, maxEvents);
        _accel.DefaultStream.Synchronize();
        var o = output.GetAsArray1D();
        var list = new List<(Vec3d, Vec3d)>();
        for (int i = 0; i < (int)o[0]; i++)
        {
            int b = 1 + i * 6;
            list.Add((new Vec3d(o[b], o[b + 1], o[b + 2]), new Vec3d(o[b + 3], o[b + 4], o[b + 5])));
        }
        return list;
    }

    private void Upload(RenderView view, Vec3d camera)
    {
        if (_uploadedScene == view.SceneVersion && ReferenceEquals(view.Primitives, _uploadedList) && camera == _uploadedCamera && _sceneBuffers.Count > 0) return;
        foreach (var b in _sceneBuffers) b.Dispose();
        _sceneBuffers.Clear();
        var host = RtSceneHost.Pack(view.Primitives, camera);
        var (tlas, order) = _lbvh.Build(host.Boxes);
        var items = new int[Math.Max(1, order.Length)];
        for (int i = 0; i < order.Length; i++) items[i] = host.BoxItems[order[i]];
        if (tlas.Length == 0) tlas = new GpuLbvhNode[1];
        T Keep<T>(T b) where T : IDisposable { _sceneBuffers.Add(b); return b; }
        _scene = new RtSceneData
        {
            Prims = Keep(_accel.Allocate1D(host.Prims)).View,
            Tris = Keep(_accel.Allocate1D(host.Tris)).View,
            Blas = Keep(_accel.Allocate1D(host.Blas)).View,
            Tlas = Keep(_accel.Allocate1D(tlas)).View,
            TlasItems = Keep(_accel.Allocate1D(items)).View,
            Planes = Keep(_accel.Allocate1D(host.Planes.Length > 0 ? host.Planes : new int[1])).View,
            TlasCount = order.Length,
            PlaneCount = host.Planes.Length,
        };
        _uploadedScene = view.SceneVersion;
        _uploadedList = view.Primitives;
        _uploadedCamera = camera;
    }

    // ================= カーネル =================

    private static float Clamp01(float x) => x < 0 ? 0 : x > 1 ? 1 : x;
    private static float Frac(float x) => x - MathF.Floor(x);

    private static uint Pack(float r, float g, float b)
    {
        uint R = (uint)(Clamp01(r) * 255f + 0.5f), G = (uint)(Clamp01(g) * 255f + 0.5f), B = (uint)(Clamp01(b) * 255f + 0.5f);
        return R | (G << 8) | (B << 16) | (255u << 24);
    }

    /// <summary>1 つの形状と光線 (カメラ相対の o, 正規化した d) の交差。法線は世界の外向き (未正規化)。</summary>
    private static PrimHit HitPrim(in RtPrim rp, RtSceneData sc, float ox0, float oy0, float oz0, float dx, float dy, float dz, float tMax)
    {
        var q = rp.G;
        float rx = ox0 - q.Cx, ry = oy0 - q.Cy, rz = oz0 - q.Cz;
        float ox = (q.M00 * rx + q.M01 * ry + q.M02 * rz) * q.Isx;
        float oy = (q.M10 * rx + q.M11 * ry + q.M12 * rz) * q.Isy;
        float oz = (q.M20 * rx + q.M21 * ry + q.M22 * rz) * q.Isz;
        float ldx = (q.M00 * dx + q.M01 * dy + q.M02 * dz) * q.Isx;
        float ldy = (q.M10 * dx + q.M11 * dy + q.M12 * dz) * q.Isy;
        float ldz = (q.M20 * dx + q.M21 * dy + q.M22 * dz) * q.Isz;
        PrimHit hh;
        if (q.Kind == 0) hh = PreviewShapes.Sphere(ox, oy, oz, ldx, ldy, ldz, q.Radius);
        else if (q.Kind == 1) hh = PreviewShapes.Box(ox, oy, oz, ldx, ldy, ldz, q.Hx, q.Hy, q.Hz);
        else if (q.Kind == 2) hh = PreviewShapes.Cylinder(ox, oy, oz, ldx, ldy, ldz, q.Radius, q.HalfHeight, false);
        else if (q.Kind == 3) hh = PreviewShapes.Cylinder(ox, oy, oz, ldx, ldy, ldz, q.Radius, q.HalfHeight, true);
        else if (q.Kind == 4) hh = PreviewShapes.Plane(oy, ldy);
        else hh = HitMesh(rp.BlasRoot, sc, ox, oy, oz, ldx, ldy, ldz, tMax);
        if (hh.T >= tMax) return PrimHit.Miss;
        // 法線を世界へ: R (n / s)、R の列 = M の行
        float vx = hh.Nx * q.Isx, vy = hh.Ny * q.Isy, vz = hh.Nz * q.Isz;
        return new PrimHit
        {
            T = hh.T,
            Nx = q.M00 * vx + q.M10 * vy + q.M20 * vz,
            Ny = q.M01 * vx + q.M11 * vy + q.M21 * vz,
            Nz = q.M02 * vx + q.M12 * vy + q.M22 * vz,
        };
    }

    private static bool SlabF(float minX, float minY, float minZ, float maxX, float maxY, float maxZ,
        float ox, float oy, float oz, float ix, float iy, float iz, float tMax)
    {
        float t0 = 0, t1 = tMax;
        float a = (minX - ox) * ix, b = (maxX - ox) * ix;
        t0 = MathF.Max(t0, MathF.Min(a, b)); t1 = MathF.Min(t1, MathF.Max(a, b));
        a = (minY - oy) * iy; b = (maxY - oy) * iy;
        t0 = MathF.Max(t0, MathF.Min(a, b)); t1 = MathF.Min(t1, MathF.Max(a, b));
        a = (minZ - oz) * iz; b = (maxZ - oz) * iz;
        t0 = MathF.Max(t0, MathF.Min(a, b)); t1 = MathF.Min(t1, MathF.Max(a, b));
        return t0 <= t1;
    }

    private static PrimHit HitMesh(int root, RtSceneData sc, float ox, float oy, float oz, float dx, float dy, float dz, float tMax)
    {
        var best = PrimHit.Miss;
        best.T = tMax;
        float ix = 1f / dx, iy = 1f / dy, iz = 1f / dz;
        var stack = LocalMemory.Allocate1D<int>(64);
        int sp = 0;
        stack[sp++] = root;
        while (sp > 0)
        {
            var nd = sc.Blas[stack[--sp]];
            if (!SlabF(nd.MinX, nd.MinY, nd.MinZ, nd.MaxX, nd.MaxY, nd.MaxZ, ox, oy, oz, ix, iy, iz, best.T)) continue;
            if (nd.Count > 0)
            {
                for (int k = 0; k < nd.Count; k++)
                {
                    int b0 = (nd.First + k) * 9;
                    var th = PreviewShapes.Triangle(ox, oy, oz, dx, dy, dz,
                        sc.Tris[b0], sc.Tris[b0 + 1], sc.Tris[b0 + 2], sc.Tris[b0 + 3], sc.Tris[b0 + 4], sc.Tris[b0 + 5], sc.Tris[b0 + 6], sc.Tris[b0 + 7], sc.Tris[b0 + 8]);
                    if (th.T < best.T) best = th;
                }
                continue;
            }
            if (sp < 63) { stack[sp++] = nd.Left; stack[sp++] = nd.Right; }
        }
        return best.T < tMax ? best : PrimHit.Miss;
    }

    /// <summary>直線の 1 区間 (0 &lt; t &lt; tMax) で最も近い形状。同じ t なら番号の小さい方 (決定的)。</summary>
    private static RtHit ClosestInSegment(RtSceneData sc, float ox, float oy, float oz, float dx, float dy, float dz, float tMax)
    {
        var hit = new RtHit { T = tMax, Prim = -1 };
        for (int k = 0; k < sc.PlaneCount; k++)
        {
            int pi = sc.Planes[k];
            var h = HitPrim(sc.Prims[pi], sc, ox, oy, oz, dx, dy, dz, hit.T * 1.0000001f + 1e-30f);
            Take(ref hit, h, pi);
        }
        if (sc.TlasCount > 0)
        {
            float ix = 1f / dx, iy = 1f / dy, iz = 1f / dz;
            var stack = LocalMemory.Allocate1D<int>(64);
            int sp = 0;
            stack[sp++] = 0;
            int n = sc.TlasCount;
            while (sp > 0)
            {
                int node = stack[--sp];
                var nd = sc.Tlas[node];
                if (!SlabF(nd.MinX, nd.MinY, nd.MinZ, nd.MaxX, nd.MaxY, nd.MaxZ, ox, oy, oz, ix, iy, iz, hit.T)) continue;
                if (node >= n - 1)
                {
                    int pi = sc.TlasItems[node - (n - 1)];
                    var h = HitPrim(sc.Prims[pi], sc, ox, oy, oz, dx, dy, dz, hit.T * 1.0000001f + 1e-30f);
                    Take(ref hit, h, pi);
                    continue;
                }
                if (sp < 63) { stack[sp++] = nd.Left; stack[sp++] = nd.Right; }
            }
        }
        if (hit.Prim >= 0)
        {
            float l = MathF.Sqrt(hit.Nx * hit.Nx + hit.Ny * hit.Ny + hit.Nz * hit.Nz);
            if (l > 0) { hit.Nx /= l; hit.Ny /= l; hit.Nz /= l; }
            hit.Px = ox + hit.T * dx; hit.Py = oy + hit.T * dy; hit.Pz = oz + hit.T * dz;
            hit.Dx = dx; hit.Dy = dy; hit.Dz = dz;
        }
        return hit;
    }

    private static void Take(ref RtHit hit, PrimHit h, int pi)
    {
        if (h.T < hit.T || (h.T == hit.T && hit.Prim >= 0 && pi < hit.Prim))
        {
            hit.T = h.T; hit.Prim = pi; hit.Nx = h.Nx; hit.Ny = h.Ny; hit.Nz = h.Nz;
        }
    }

    /// <summary>光線を伝搬器の区間ごとに追い、最初に当たった形状を返す。T は全区間の合計の長さ。</summary>
    private static RtHit Trace<TProp>(TProp prop, RtSceneData sc, float ox, float oy, float oz, float dx, float dy, float dz, float tMax)
        where TProp : struct, IRayPropagator<float>
    {
        var ray = new RayState<float> { Ox = ox, Oy = oy, Oz = oz, Dx = dx, Dy = dy, Dz = dz, EnergyRatio = 1f };
        float traveled = 0;
        var miss = new RtHit { T = float.PositiveInfinity, Prim = -1, Dx = dx, Dy = dy, Dz = dz };
        for (int guard = 0; guard < 4096; guard++)
        {
            if (!prop.NextSegment(ref ray, out var seg)) return miss;
            float limit = MathF.Min(seg.Length, tMax - traveled);
            var h = ClosestInSegment(sc, seg.Ox, seg.Oy, seg.Oz, seg.Dx, seg.Dy, seg.Dz, limit);
            if (h.Prim >= 0) { h.T += traveled; return h; }
            traveled += seg.Length;
            prop.EndSegment(ref ray, seg);
            miss.Dx = ray.Dx; miss.Dy = ray.Dy; miss.Dz = ray.Dz;
            if (traveled >= tMax) return miss;
        }
        return miss;
    }

    /// <summary>自分自身に当たらないよう、面から少し離す量 (カメラからの距離に比例)。</summary>
    private static float Offset(float px, float py, float pz) =>
        1e-4f * (1f + MathF.Max(MathF.Abs(px), MathF.Max(MathF.Abs(py), MathF.Abs(pz))));

    /// <summary>屈折 (スネルの法則)。全反射なら false。n は入射側を向いた法線、eta = n1/n2。</summary>
    public static bool Refract(float dx, float dy, float dz, float nx, float ny, float nz, float eta, out float tx, out float ty, out float tz)
    {
        float cosi = -(dx * nx + dy * ny + dz * nz);
        float k = 1f - eta * eta * (1f - cosi * cosi);
        if (k < 0) { tx = ty = tz = 0; return false; }
        float a = eta * cosi - MathF.Sqrt(k);
        tx = eta * dx + a * nx; ty = eta * dy + a * ny; tz = eta * dz + a * nz;
        float l = MathF.Sqrt(tx * tx + ty * ty + tz * tz);
        tx /= l; ty /= l; tz /= l;
        return true;
    }

    /// <summary>フレネル反射率 (誘電体、偏光なしの厳密式)。</summary>
    public static float Fresnel(float cosi, float eta)
    {
        float sin2t = eta * eta * (1f - cosi * cosi);
        if (sin2t >= 1f) return 1f;
        float cost = MathF.Sqrt(1f - sin2t);
        float rs = (eta * cosi - cost) / (eta * cosi + cost);
        float rp = (cosi - eta * cost) / (cosi + eta * cost);
        return 0.5f * (rs * rs + rp * rp);
    }

    private static void Push(ArrayView<RtPending> q, int baseIdx, ref int count, float ox, float oy, float oz, float dx, float dy, float dz, float wr, float wg, float wb, int depth)
    {
        if (count >= PendingPerPixel || wr + wg + wb < 1e-4f) return;
        q[baseIdx + count] = new RtPending { Ox = ox, Oy = oy, Oz = oz, Dx = dx, Dy = dy, Dz = dz, Wr = wr, Wg = wg, Wb = wb, Depth = depth };
        count++;
    }

    /// <summary>格子と座標軸を重ねる (主光線のみ)。物体より手前にある部分だけ。</summary>
    private static void Grid(PreviewParams p, float sx, float sy, float dx, float dy, float dz, float hitT, ref float r, ref float g, ref float b)
    {
        float pixel = 2f * p.TanHalf / p.Height;
        float Dx = p.Fx + sx * p.Rx + sy * p.Ux, Dy = p.Fy + sx * p.Ry + sy * p.Uy, Dz = p.Fz + sx * p.Rz + sy * p.Uz;
        float inv = 1f / MathF.Sqrt(Dx * Dx + Dy * Dy + Dz * Dz);
        if (Dy * p.CamY < 0)
        {
            float tu = -p.CamY / Dy;
            float t = tu / inv;
            if (t <= hitT * 1.001f)
            {
                float wx = p.CamX + tu * Dx, wz = p.CamZ + tu * Dz;
                float ax_ = tu * (p.Rx - Dx * p.Ry / Dy), az_ = tu * (p.Rz - Dz * p.Ry / Dy);
                float bx_ = tu * (p.Ux - Dx * p.Uy / Dy), bz_ = tu * (p.Uz - Dz * p.Uy / Dy);
                float footX = pixel * (MathF.Abs(ax_) + MathF.Abs(bx_));
                float footZ = pixel * (MathF.Abs(az_) + MathF.Abs(bz_));
                float minor = GridLine(wx, 1f, footX) * Clamp01(1.5f - footX * 4f) + GridLine(wz, 1f, footZ) * Clamp01(1.5f - footZ * 4f);
                float major = GridLine(wx, 10f, 1.5f * footX) * Clamp01(1.5f - footX * 0.4f) + GridLine(wz, 10f, 1.5f * footZ) * Clamp01(1.5f - footZ * 0.4f);
                float fade = MathF.Exp(-t / 400f);
                float a = Clamp01(0.25f * Clamp01(minor) + 0.45f * Clamp01(major)) * fade;
                r = r + (0.85f - r) * a; g = g + (0.85f - g) * a; b = b + (0.88f - b) * a;
                float axx = (1f - Clamp01(MathF.Abs(wz) / (1.5f * footZ))) * Clamp01(2f - footZ * 0.05f);
                float azz = (1f - Clamp01(MathF.Abs(wx) / (1.5f * footX))) * Clamp01(2f - footX * 0.05f);
                r = r + (0.85f - r) * axx; g = g + (0.25f - g) * axx; b = b + (0.25f - b) * axx;
                r = r + (0.25f - r) * azz; g = g + (0.40f - g) * azz; b = b + (0.90f - b) * azz;
            }
        }
        // Y 軸 (原点を通る鉛直線)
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
    }

    private static float GridLine(float a, float spacing, float w)
    {
        float s = a / spacing;
        float d = MathF.Abs(Frac(s + 0.5f) - 0.5f) * spacing;
        return 1f - Clamp01(d / w);
    }

    /// <summary>空 (光線が何にも当たらなかったとき)。直接見た平行光源は太陽の円盤として足す。</summary>
    private static void SkyRadiance(RtEnvData env, float dx, float dy, float dz, bool showSun, out float r, out float g, out float b)
    {
        if (env.Sky.Kind == 2) Sky.Image(env.Sky, env.SkyImage, dx, dy, dz, out r, out g, out b);
        else Sky.Analytic(env.Sky, dx, dy, dz, out r, out g, out b);
        if (!showSun) return;
        for (int i = 0; i < env.LightCount; i++)
        {
            var l = env.Lights[i];
            if (l.Kind != 0) continue;
            if (-(dx * l.Dx + dy * l.Dy + dz * l.Dz) >= l.CosSun)
            {
                r += l.R * l.SunRadiance; g += l.G * l.SunRadiance; b += l.B * l.SunRadiance;
            }
        }
    }

    /// <summary>GGX の法線分布 D と Smith の遮蔽 G (Schlick 近似) の積を 4 (n·l)(n·v) で割ったもの。</summary>
    private static float GgxSpec(float nh, float nl, float nv, float rough)
    {
        float a = MathF.Max(rough * rough, 0.002f);
        float a2 = a * a;
        float d = nh * nh * (a2 - 1f) + 1f;
        float D = a2 / (MathF.PI * d * d);
        float k = a * 0.5f;
        float G = nl / (nl * (1f - k) + k) * (nv / (nv * (1f - k) + k));
        return D * G / MathF.Max(4f * nl * nv, 1e-6f);
    }

    private static float Schlick(float f0, float c)
    {
        float m = 1f - Clamp01(c);
        float m2 = m * m;
        return f0 + (1f - f0) * m2 * m2 * m;
    }

    private static void Kernel<TProp>(Index1D index, ArrayView<float> linear, PreviewParams p, RtSettings set, RtSceneData sc, RtEnvData env, ArrayView<RtPending> pending)
        where TProp : struct, IRayPropagator<float>
    {
        var prop = default(TProp);
        int x = index % p.Width, y = index / p.Width;
        float sx = ((x + 0.5f) / p.Width * 2f - 1f) * p.TanHalf * p.Aspect;
        float sy = (1f - (y + 0.5f) / p.Height * 2f) * p.TanHalf;
        float Dx = p.Fx + sx * p.Rx + sy * p.Ux, Dy = p.Fy + sx * p.Ry + sy * p.Uy, Dz = p.Fz + sx * p.Rz + sy * p.Uz;
        float inv = 1f / MathF.Sqrt(Dx * Dx + Dy * Dy + Dz * Dz);
        float dx = Dx * inv, dy = Dy * inv, dz = Dz * inv;

        int qb = index * PendingPerPixel;
        int count = 0;
        Push(pending, qb, ref count, 0, 0, 0, dx, dy, dz, 1, 1, 1, 0);
        float r = 0, g = 0, b = 0;
        float primaryT = float.PositiveInfinity;
        int done = 0;
        while (done < count)
        {
            var job = pending[qb + done];
            done++;
            var h = Trace(prop, sc, job.Ox, job.Oy, job.Oz, job.Dx, job.Dy, job.Dz, float.PositiveInfinity);
            if (job.Depth == 0) primaryT = h.T;
            if (h.Prim < 0)
            {
                SkyRadiance(env, h.Dx, h.Dy, h.Dz, true, out float kr, out float kg, out float kb);
                r += job.Wr * kr; g += job.Wg * kg; b += job.Wb * kb;
                continue;
            }
            var m = sc.Prims[h.Prim];
            float nx = h.Nx, ny = h.Ny, nz = h.Nz;
            bool entering = h.Dx * nx + h.Dy * ny + h.Dz * nz < 0;
            // 入射側を向いた法線と、視線の向き (面から目へ)
            float fx = entering ? nx : -nx, fy = entering ? ny : -ny, fz = entering ? nz : -nz;
            float vx = -h.Dx, vy = -h.Dy, vz = -h.Dz;
            float nv = MathF.Max(fx * vx + fy * vy + fz * vz, 1e-4f);
            float off = Offset(h.Px, h.Py, h.Pz);
            float cr = m.G.Cr, cg = m.G.Cg, cb = m.G.Cb;
            float metal = Clamp01(m.Metallic), trans = Clamp01(m.Transmission) * (1f - metal);
            float rough = Clamp01(m.Roughness);
            // 拡散の割合: 鏡面で反射した残り (1 - Fv) だけが拡散する (パストレースと同じ式、エネルギー保存)
            float diff = (1f - metal) * (1f - trans) * (1f - Schlick(0.04f, nv));
            // 鏡面の反射率 (垂直入射): 誘電体 0.04、金属は色
            float f0r = 0.04f + (cr - 0.04f) * metal, f0g = 0.04f + (cg - 0.04f) * metal, f0b = 0.04f + (cb - 0.04f) * metal;
            // 発光
            r += job.Wr * m.Er; g += job.Wg * m.Eg; b += job.Wb * m.Eb;
            // 直接光 (影あり): 拡散 (反射率/π) + GGX の鏡面のハイライト
            float ox = h.Px + fx * off, oy = h.Py + fy * off, oz = h.Pz + fz * off;
            for (int li = 0; li < env.LightCount; li++)
            {
                var l = env.Lights[li];
                float lx, ly, lz, er, eg, eb, dist;
                if (l.Kind == 0)
                {
                    lx = -l.Dx; ly = -l.Dy; lz = -l.Dz; dist = float.PositiveInfinity;
                    er = l.R; eg = l.G; eb = l.B;
                }
                else
                {
                    lx = l.Px - h.Px; ly = l.Py - h.Py; lz = l.Pz - h.Pz;
                    float d2 = lx * lx + ly * ly + lz * lz;
                    dist = MathF.Sqrt(d2);
                    if (dist <= l.Radius) continue;
                    lx /= dist; ly /= dist; lz /= dist;
                    float att = 1f / d2;
                    if (l.Kind == 2)
                    {
                        float c = -(lx * l.Dx + ly * l.Dy + lz * l.Dz);
                        float t = l.CosInner > l.CosOuter ? Clamp01((c - l.CosOuter) / (l.CosInner - l.CosOuter)) : (c >= l.CosOuter ? 1f : 0f);
                        att *= t * t * (3f - 2f * t);
                    }
                    er = l.R * att; eg = l.G * att; eb = l.B * att;
                    dist -= l.Radius;
                }
                float nl = fx * lx + fy * ly + fz * lz;
                if (nl <= 0 || er + eg + eb <= 0) continue;
                var sh = Trace(prop, sc, ox, oy, oz, lx, ly, lz, dist * 0.9999f);
                if (sh.Prim >= 0) continue;
                float hx = lx + vx, hy = ly + vy, hz = lz + vz;
                float hl = MathF.Sqrt(hx * hx + hy * hy + hz * hz);
                float nh = hl > 0 ? MathF.Max(0f, (fx * hx + fy * hy + fz * hz) / hl) : 0f;
                float vh = hl > 0 ? MathF.Max(0f, (vx * hx + vy * hy + vz * hz) / hl) : 0f;
                float spec = GgxSpec(nh, nl, nv, rough) * (1f - trans);
                float kd = diff / MathF.PI;
                r += job.Wr * er * nl * (kd * cr + spec * Schlick(f0r, vh));
                g += job.Wg * eg * nl * (kd * cg + spec * Schlick(f0g, vh));
                b += job.Wb * eb * nl * (kd * cb + spec * Schlick(f0b, vh));
            }
            // 環境光 (空からの拡散。遮蔽は考えない)
            {
                float px2 = fx * fx, py2 = fy * fy, pz2 = fz * fz;
                int ix = fx >= 0 ? 0 : 1, iy = fy >= 0 ? 2 : 3, iz = fz >= 0 ? 4 : 5;
                float ar = px2 * env.Ambient[ix * 3] + py2 * env.Ambient[iy * 3] + pz2 * env.Ambient[iz * 3];
                float ag = px2 * env.Ambient[ix * 3 + 1] + py2 * env.Ambient[iy * 3 + 1] + pz2 * env.Ambient[iz * 3 + 1];
                float ab = px2 * env.Ambient[ix * 3 + 2] + py2 * env.Ambient[iy * 3 + 2] + pz2 * env.Ambient[iz * 3 + 2];
                r += job.Wr * diff * cr * ar; g += job.Wg * diff * cg * ag; b += job.Wb * diff * cb * ab;
            }
            float cosi = nv;
            float rx = h.Dx + 2f * cosi * fx, ry = h.Dy + 2f * cosi * fy, rz = h.Dz + 2f * cosi * fz;
            float gloss = (1f - rough) * (1f - rough);   // 粗い面の鏡面反射は弱める (リアルタイムの近似。パストレースで正しく扱う)
            if (job.Depth >= set.MaxBounces)
            {
                // これ以上追わない: 鏡面反射の分は空で近似する
                if (metal > 0 || diff > 0)
                {
                    SkyRadiance(env, rx, ry, rz, false, out float kr, out float kg, out float kb);
                    r += job.Wr * Schlick(f0r, cosi) * gloss * (1f - trans) * kr;
                    g += job.Wg * Schlick(f0g, cosi) * gloss * (1f - trans) * kg;
                    b += job.Wb * Schlick(f0b, cosi) * gloss * (1f - trans) * kb;
                }
                continue;
            }
            // 不透明な面の鏡面反射 (金属は色付き、誘電体は約 4%)
            if (trans < 1f)
            {
                float w = gloss * (1f - trans);
                Push(pending, qb, ref count, ox, oy, oz, rx, ry, rz,
                    job.Wr * w * Schlick(f0r, cosi), job.Wg * w * Schlick(f0g, cosi), job.Wb * w * Schlick(f0b, cosi), job.Depth + 1);
            }
            // 透過: フレネルで反射と屈折に分ける
            if (trans > 0)
            {
                float eta = entering ? 1f / m.Ior : m.Ior;
                float F = Fresnel(cosi, eta);
                Push(pending, qb, ref count, ox, oy, oz, rx, ry, rz,
                    job.Wr * trans * F, job.Wg * trans * F, job.Wb * trans * F, job.Depth + 1);
                if (F < 1f && Refract(h.Dx, h.Dy, h.Dz, fx, fy, fz, eta, out float tx, out float ty, out float tz))
                {
                    float w = trans * (1f - F);
                    Push(pending, qb, ref count, h.Px - fx * off, h.Py - fy * off, h.Pz - fz * off, tx, ty, tz,
                        job.Wr * w * cr, job.Wg * w * cg, job.Wb * w * cb, job.Depth + 1);
                }
            }
        }
        linear[index * 3] = r; linear[index * 3 + 1] = g; linear[index * 3 + 2] = b;
        linear[p.Width * p.Height * 3 + index] = primaryT;
    }

    /// <summary>リニア → sRGB (IEC 61966-2-1)。</summary>
    public static float ToSrgb(float c)
    {
        c = Clamp01(c);
        return c <= 0.0031308f ? 12.92f * c : 1.055f * MathF.Pow(c, 1f / 2.4f) - 0.055f;
    }

    /// <summary>ACES の近似 (Narkowicz 2015)。0〜∞ を 0〜1 に滑らかに収める。</summary>
    public static float Aces(float x)
    {
        x = MathF.Max(0f, x);
        return Clamp01(x * (2.51f * x + 0.03f) / (x * (2.43f * x + 0.59f) + 0.14f));
    }

    /// <summary>露出をかけ、トーンマッピングして sRGB にし、格子と座標軸を重ねる。</summary>
    private static void DisplayKernel(Index1D index, ArrayView<float> linear, ArrayView<float> depth, ArrayView<uint> output, PreviewParams p, RtSettings set, float exposure)
    {
        float lr = linear[index * 3] * exposure, lg = linear[index * 3 + 1] * exposure, lb = linear[index * 3 + 2] * exposure;
        if (set.ToneMap != 0) { lr = Aces(lr); lg = Aces(lg); lb = Aces(lb); }
        float r = ToSrgb(lr), g = ToSrgb(lg), b = ToSrgb(lb);
        if (set.ShowGrid != 0)
        {
            int x = index % p.Width, y = index / p.Width;
            float sx = ((x + 0.5f) / p.Width * 2f - 1f) * p.TanHalf * p.Aspect;
            float sy = (1f - (y + 0.5f) / p.Height * 2f) * p.TanHalf;
            float Dx = p.Fx + sx * p.Rx + sy * p.Ux, Dy = p.Fy + sx * p.Ry + sy * p.Uy, Dz = p.Fz + sx * p.Rz + sy * p.Uz;
            float inv = 1f / MathF.Sqrt(Dx * Dx + Dy * Dy + Dz * Dz);
            Grid(p, sx, sy, Dx * inv, Dy * inv, Dz * inv, depth[p.Width * p.Height * 3 + index], ref r, ref g, ref b);
        }
        output[index] = Pack(r, g, b);
    }

    private static void ProbeKernel<TProp>(Index1D index, PreviewParams unused, RtSceneData sc, ArrayView<float> input, ArrayView<float> output, int maxEvents)
        where TProp : struct, IRayPropagator<float>
    {
        var prop = default(TProp);
        float ox = input[0], oy = input[1], oz = input[2], dx = input[3], dy = input[4], dz = input[5];
        int n = 0;
        for (int e = 0; e < maxEvents; e++)
        {
            var h = Trace(prop, sc, ox, oy, oz, dx, dy, dz, float.PositiveInfinity);
            if (h.Prim < 0) break;
            var m = sc.Prims[h.Prim];
            float nx = h.Nx, ny = h.Ny, nz = h.Nz;
            bool entering = h.Dx * nx + h.Dy * ny + h.Dz * nz < 0;
            float fx = entering ? nx : -nx, fy = entering ? ny : -ny, fz = entering ? nz : -nz;
            float off = Offset(h.Px, h.Py, h.Pz);
            float tx, ty, tz;
            if (m.Transmission <= 0 || !Refract(h.Dx, h.Dy, h.Dz, fx, fy, fz, entering ? 1f / m.Ior : m.Ior, out tx, out ty, out tz))
            {
                float cosi = -(h.Dx * fx + h.Dy * fy + h.Dz * fz);
                tx = h.Dx + 2f * cosi * fx; ty = h.Dy + 2f * cosi * fy; tz = h.Dz + 2f * cosi * fz;
            }
            int bb = 1 + n * 6;
            output[bb] = h.Px; output[bb + 1] = h.Py; output[bb + 2] = h.Pz;
            output[bb + 3] = tx; output[bb + 4] = ty; output[bb + 5] = tz;
            n++;
            bool goesIn = tx * fx + ty * fy + tz * fz < 0;
            float s = goesIn ? -off : off;
            ox = h.Px + fx * s; oy = h.Py + fy * s; oz = h.Pz + fz * s;
            dx = tx; dy = ty; dz = tz;
        }
        output[0] = n;
    }

    public void Dispose()
    {
        foreach (var b in _sceneBuffers) b.Dispose();
        _buffer?.Dispose();
        _pending?.Dispose();
        _linear?.Dispose();
        _accum?.Dispose();
        _rows?.Dispose();
        foreach (var b in _envBuffers) b.Dispose();
    }
}
