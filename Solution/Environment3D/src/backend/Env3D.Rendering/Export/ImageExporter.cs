using System.Diagnostics;
using System.Text.Json;
using Env3D.Core.Mathematics;
using Env3D.Geometry.Bvh;
using ILGPU;
using ILGPU.Runtime;

namespace Env3D.Rendering.Export;

/// <summary>高解像度出力の設定 (設計 04 §7)。</summary>
public sealed record ExportSettings(int Width, int Height, int SamplesPerPixel = 256, int MaxBounces = 8, bool Png16 = false, int TileSize = 256, int CausticPhotons = 1 << 18);

/// <summary>進捗 (0〜1) と残り時間の見込み。</summary>
public readonly record struct ExportProgress(double Fraction, TimeSpan? Remaining);

/// <summary>出力の結果。Linear はリニアな放射輝度 (W/(m²·sr)、RGB を画素ごとに 3 個、上の行から)。</summary>
public sealed record ExportResult(int Width, int Height, float[] Linear, float ExposureScale, TimeSpan Elapsed);

/// <summary>
/// 高解像度出力 (設計 04 §7)。倍精度のパストレース (光線・交差・累積) を 256×256 のタイルに分けて GPU で回す。
/// 物理は計算し直さず、渡された描画の状態をそのまま描く。乱数は画面全体での画素番号で決めるので、タイルの分け方に依らず同じ絵になる。
/// 格子・座標軸 (表示の補助) は描かない。
/// </summary>
public sealed class ImageExporter : IDisposable
{
    private readonly Accelerator _accel;
    private readonly GpuLbvh _lbvh;
    private readonly Action<AcceleratorStream, Index1D, ArrayView<double>, RtCameraD, RtSettings, RtSceneDataD, RtEnvDataD, int> _path;
    private readonly Action<AcceleratorStream, Index1D, ArrayView<double>, RtPhotonSettingsD, ArrayView<RtPhotonTargetD>, RtSceneDataD, RtEnvDataD> _photon;
    /// <summary>フォトンマップの数 (標本の束ごとに順に使い、半径を縮める)。</summary>
    public const int MaxCausticMaps = 8;

    public ImageExporter(Accelerator accel)
    {
        _accel = accel;
        _lbvh = new GpuLbvh(accel);
        _path = accel.LoadAutoGroupedKernel<Index1D, ArrayView<double>, RtCameraD, RtSettings, RtSceneDataD, RtEnvDataD, int>(RtDevD.PathKernel<FlatPropagator>);
        _photon = accel.LoadAutoGroupedKernel<Index1D, ArrayView<double>, RtPhotonSettingsD, ArrayView<RtPhotonTargetD>, RtSceneDataD, RtEnvDataD>(RtDevD.PhotonKernel<FlatPropagator>);
    }

    /// <summary>倍精度のカメラ。タイルの位置は後で入れる。</summary>
    public static RtCameraD Camera(CameraState c, int width, int height)
    {
        Vec3d r = c.Right, u = c.Up, f = c.Forward;
        return new RtCameraD
        {
            Rx = r.X, Ry = r.Y, Rz = r.Z, Ux = u.X, Uy = u.Y, Uz = u.Z, Fx = f.X, Fy = f.Y, Fz = f.Z,
            TanHalf = Math.Tan(c.FovYDeg * Math.PI / 360.0), Aspect = (double)width / height,
            Width = width, Height = height, FullWidth = width, FullHeight = height,
        };
    }

    /// <summary>描く。progress はタイルごと (長いタイルでは標本の途中でも) に呼ぶ。中止は OperationCanceledException。</summary>
    public ExportResult Render(RenderView view, CameraState camera, ExportSettings set, IProgress<ExportProgress>? progress = null, CancellationToken cancel = default)
    {
        if (set.Width < 1 || set.Height < 1 || set.SamplesPerPixel < 1) throw new ArgumentException("出力の設定が正しくありません");
        var sw = Stopwatch.StartNew();
        var env = view.Env;
        var buffers = new List<IDisposable>();
        T Keep<T>(T b) where T : IDisposable { buffers.Add(b); return b; }
        try
        {
            // シーン (倍精度、カメラ相対)。TLAS の箱は単精度 (外側に丸めて保守的)
            var host = RtSceneHostD.Pack(view.Primitives, camera.Position,
                p => HdrImage.Load(Path.GetFullPath(Path.Combine(env.SceneDirectory ?? Environment.CurrentDirectory, p))));
            var (tlas, order) = _lbvh.Build(host.Boxes);
            var items = new int[Math.Max(1, order.Length)];
            for (int i = 0; i < order.Length; i++) items[i] = host.BoxItems[order[i]];
            if (tlas.Length == 0) tlas = new GpuLbvhNode[1];
            var scene = new RtSceneDataD
            {
                Prims = Keep(_accel.Allocate1D(host.Prims)).View,
                Tris = Keep(_accel.Allocate1D(host.Tris)).View,
                Blas = Keep(_accel.Allocate1D(host.Blas)).View,
                Tlas = Keep(_accel.Allocate1D(tlas)).View,
                TlasItems = Keep(_accel.Allocate1D(items)).View,
                Planes = Keep(_accel.Allocate1D(host.Planes.Length > 0 ? host.Planes : new int[1])).View,
                TlasCount = order.Length,
                PlaneCount = host.Planes.Length,
                Infinite = Keep(_accel.Allocate1D(host.Infinite.Length > 0 ? host.Infinite : new int[1])).View,
                InfiniteCount = host.Infinite.Length,
                Images = Keep(_accel.Allocate1D(host.Images)).View,
                Tables = Keep(_accel.Allocate1D(host.Tables)).View,
                Photons = Keep(_accel.Allocate1D(new double[RtDevD.PhotonStride])).View,
                PhotonCells = Keep(_accel.Allocate1D(new int[2])).View,
            };
            // 光源 (環境光の立方体はリアルタイム専用なのでパストレースでは使わない)
            var lights = new GpuLightD[Math.Max(1, env.Lights.Count)];
            var tables = new List<float>();
            for (int i = 0; i < env.Lights.Count; i++) lights[i] = RtDevD.ToGpu(env.Lights[i], camera.Position, tables);
            var envD = new RtEnvDataD
            {
                Lights = Keep(_accel.Allocate1D(lights)).View,
                LightCount = env.Lights.Count,
                Ambient = Keep(_accel.Allocate1D(new double[18])).View,
                Spec = Keep(_accel.Allocate1D(Spectra.DeviceTablesD(tables))).View,
            };

            // 集光模様のフォトンマップ (標本の束 16 個ごとに順に使う)
            int batches = (set.SamplesPerPixel + 15) / 16;
            var maps = BuildCausticMaps(host, lights, env.Lights.Count, scene, envD, set, Math.Min(MaxCausticMaps, batches), Math.Tan(camera.FovYDeg * Math.PI / 360.0), b => Keep(b));

            int ts = Math.Max(16, set.TileSize);
            int tilesX = (set.Width + ts - 1) / ts, tilesY = (set.Height + ts - 1) / ts;
            long totalWork = (long)set.Width * set.Height * set.SamplesPerPixel, done = 0;
            var linear = new float[set.Width * set.Height * 3];
            var accum = Keep(_accel.Allocate1D<double>((long)ts * ts * 3));
            var cam = Camera(camera, set.Width, set.Height);
            var rs = new RtSettings { MaxBounces = set.MaxBounces };
            var stream = _accel.DefaultStream;
            progress?.Report(new ExportProgress(0, null));
            for (int ty = 0; ty < tilesY; ty++)
                for (int tx = 0; tx < tilesX; tx++)
                {
                    int x0 = tx * ts, y0 = ty * ts;
                    int w = Math.Min(ts, set.Width - x0), h = Math.Min(ts, set.Height - y0);
                    var tc = cam;
                    tc.OffsetX = x0; tc.OffsetY = y0; tc.Width = w; tc.Height = h;
                    accum.MemSetToZero(stream);
                    // 標本を 16 個ずつ回し、その間に中止と進捗を見る
                    for (int s0 = 0; s0 < set.SamplesPerPixel; s0 += 16)
                    {
                        cancel.ThrowIfCancellationRequested();
                        int s1 = Math.Min(set.SamplesPerPixel, s0 + 16);
                        var sk = maps.Count > 0 ? maps[(s0 / 16) * maps.Count / batches] : scene;
                        for (int s = s0; s < s1; s++) _path(stream, w * h, accum.View, tc, rs, sk, envD, s);
                        stream.Synchronize();
                        done += (long)w * h * (s1 - s0);
                        double frac = (double)done / totalWork;
                        TimeSpan? eta = frac > 0 ? TimeSpan.FromSeconds(sw.Elapsed.TotalSeconds * (1 - frac) / frac) : null;
                        progress?.Report(new ExportProgress(frac, eta));
                    }
                    var a = accum.GetAsArray1D();
                    double inv = 1.0 / set.SamplesPerPixel;
                    for (int y = 0; y < h; y++)
                        for (int x = 0; x < w; x++)
                            for (int c = 0; c < 3; c++)
                                linear[((y0 + y) * set.Width + x0 + x) * 3 + c] = (float)(a[(y * w + x) * 3 + c] * inv);
                }
            float exposure = env.Settings.AutoExposure ? AutoExposure(linear) : (float)(1.0 / (1.2 * Math.Pow(2, env.Settings.ExposureEv)));
            return new ExportResult(set.Width, set.Height, linear, exposure, sw.Elapsed);
        }
        finally
        {
            foreach (var b in buffers) b.Dispose();
        }
    }

    /// <summary>
    /// 集光模様のフォトンマップを count 枚作る (設計 04 §7)。鏡・ガラスの物体と光源がなければ空。
    /// 半径は 1 枚目が対象の距離での 4 画素ぶんで、k 枚目は k^(-1/6) 倍に縮める (Knaus と Zwicker 2011、α = 2/3)。
    /// </summary>
    private List<RtSceneDataD> BuildCausticMaps(RtSceneHostD host, GpuLightD[] lights, int lightCount, RtSceneDataD scene, RtEnvDataD envD,
        ExportSettings set, int count, double tanHalf, Func<IDisposable, IDisposable> keep)
    {
        var result = new List<RtSceneDataD>();
        if (set.CausticPhotons <= 0 || lightCount == 0) return result;
        var targets = new List<RtPhotonTargetD>();
        double sceneR = 1;
        foreach (var b in host.Boxes)
            sceneR = Math.Max(sceneR, Math.Max(Math.Max(Math.Abs(b.MinX), Math.Abs(b.MaxX)), Math.Max(Math.Max(Math.Abs(b.MinY), Math.Abs(b.MaxY)), Math.Max(Math.Abs(b.MinZ), Math.Abs(b.MaxZ)))));
        for (int bi = 0; bi < host.Boxes.Length; bi++)
        {
            var b = host.Boxes[bi];
            var pr = host.Prims[host.BoxItems[bi]];
            double metal = Math.Clamp(pr.Metallic, 0, 1), trans = Math.Clamp(pr.Transmission, 0, 1) * (1 - metal);
            if (!(trans > 0 || pr.Roughness < RtDevD.GlossyRough)) continue;
            double cx = 0.5 * (b.MinX + b.MaxX), cy = 0.5 * (b.MinY + b.MaxY), cz = 0.5 * (b.MinZ + b.MaxZ);
            double ex = b.MaxX - b.MinX, ey = b.MaxY - b.MinY, ez = b.MaxZ - b.MinZ;
            double rad = 0.5 * Math.Sqrt(ex * ex + ey * ey + ez * ez);
            if (!(rad > 0) || double.IsInfinity(rad)) continue;
            for (int li = 0; li < lightCount; li++)
            {
                var l = lights[li];
                double power = (l.R + l.G + l.B) / 3;
                if (!(power > 0)) power = l.S.Scale;
                double wgt;
                if (l.Kind == 0) wgt = power * Math.PI * rad * rad;
                else
                {
                    double dx = cx - l.Px, dy = cy - l.Py, dz = cz - l.Pz, d = Math.Sqrt(dx * dx + dy * dy + dz * dz);
                    if (d <= rad * 1.0001) continue;
                    wgt = power * 2 * Math.PI * (1 - Math.Sqrt(1 - rad * rad / (d * d)));
                }
                if (wgt > 0) targets.Add(new RtPhotonTargetD { Light = li, Cx = cx, Cy = cy, Cz = cz, R = rad, Prob = wgt });
            }
        }
        if (targets.Count == 0) return result;
        double total = targets.Sum(t => t.Prob), acc = 0, meanDist = 0;
        var ta = targets.ToArray();
        for (int i = 0; i < ta.Length; i++)
        {
            ta[i].Prob /= total;
            acc += ta[i].Prob;
            ta[i].Cdf = acc;
            meanDist += ta[i].Prob * Math.Sqrt(ta[i].Cx * ta[i].Cx + ta[i].Cy * ta[i].Cy + ta[i].Cz * ta[i].Cz);
        }
        ta[^1].Cdf = 1;
        double r1 = Math.Max(1e-5, 4 * 2 * tanHalf * meanDist / set.Height);
        var tbuf = (MemoryBuffer1D<RtPhotonTargetD, Stride1D.Dense>)keep(_accel.Allocate1D(ta));
        int n = set.CausticPhotons;
        using var outBuf = _accel.Allocate1D<double>((long)n * RtDevD.PhotonSlots * RtDevD.PhotonStride);
        for (int k = 0; k < count; k++)
        {
            double r = r1 * Math.Pow(k + 1, -1.0 / 6);
            var ps = new RtPhotonSettingsD { Count = n, TargetCount = ta.Length, Map = k, SceneRadius = 4 * sceneR };
            _photon(_accel.DefaultStream, n, outBuf.View, ps, tbuf.View, scene, envD);
            _accel.DefaultStream.Synchronize();
            var (photons, cells, mask) = PhotonGrid(outBuf.GetAsArray1D(), r);
            var sk = scene;
            sk.Photons = ((MemoryBuffer1D<double, Stride1D.Dense>)keep(_accel.Allocate1D(photons))).View;
            sk.PhotonCells = ((MemoryBuffer1D<int, Stride1D.Dense>)keep(_accel.Allocate1D(cells))).View;
            sk.PhotonHashMask = mask;
            sk.PhotonRadius = r;
            sk.CausticMode = 1;
            result.Add(sk);
        }
        return result;
    }

    /// <summary>空きを除いたフォトンを格子の番号順に並べ、番号ごとの範囲 (長さ mask + 2) を作る。</summary>
    public static (double[] Photons, int[] Cells, int Mask) PhotonGrid(double[] raw, double r)
    {
        int stride = RtDevD.PhotonStride;
        var idx = new List<int>();
        for (int i = 0; i * stride < raw.Length; i++)
            if (raw[i * stride + 6] > 0 && double.IsFinite(raw[i * stride + 6])) idx.Add(i);
        int size = 16;
        while (size < 2 * idx.Count) size *= 2;
        int mask = size - 1;
        var hash = new int[idx.Count];
        var cells = new int[size + 1];
        for (int j = 0; j < idx.Count; j++)
        {
            int o = idx[j] * stride;
            hash[j] = RtDevD.PhotonHash((int)Math.Floor(raw[o] / r), (int)Math.Floor(raw[o + 1] / r), (int)Math.Floor(raw[o + 2] / r), mask);
            cells[hash[j] + 1]++;
        }
        for (int h = 0; h < size; h++) cells[h + 1] += cells[h];
        var fill = (int[])cells.Clone();
        var photons = new double[Math.Max(1, idx.Count) * stride];
        for (int j = 0; j < idx.Count; j++)
            Array.Copy(raw, idx[j] * stride, photons, fill[hash[j]]++ * stride, stride);
        return (photons, cells, mask);
    }

    /// <summary>自動露出 (リアルタイムと同じ: 明るさのある画素の輝度の幾何平均を 0.18 に)。</summary>
    public static float AutoExposure(float[] linear)
    {
        double sum = 0; long count = 0;
        for (int i = 0; i + 2 < linear.Length; i += 3)
        {
            double lum = 0.2126 * linear[i] + 0.7152 * linear[i + 1] + 0.0722 * linear[i + 2];
            if (lum > 1e-20) { sum += Math.Log(lum); count++; }
        }
        return count > 0 ? (float)(0.18 / Math.Exp(sum / count)) : 1f;
    }

    /// <summary>表示用の値 (露出 → トーンマッピング → sRGB、0〜1)。</summary>
    public static float[] ToDisplay(ExportResult r, bool aces)
    {
        var o = new float[r.Linear.Length];
        for (int i = 0; i < o.Length; i++)
        {
            float v = r.Linear[i] * r.ExposureScale;
            if (aces) v = RayTracer.Aces(v);
            o[i] = RayTracer.ToSrgb(v);
        }
        return o;
    }

    /// <summary>
    /// PNG と、同名の JSON (シーン・カメラ・StepIndex・描画設定) を書く。ファイル名は シーン名_時刻_stepN。書いた PNG のパスを返す。
    /// </summary>
    /// <summary>シーン名をファイル名に使える形にする。</summary>
    public static string SafeName(string sceneName) =>
        string.Concat((string.IsNullOrWhiteSpace(sceneName) ? "scene" : sceneName).Select(ch => Path.GetInvalidFileNameChars().Contains(ch) ? '_' : ch));

    public static string Save(ExportResult r, string folder, string sceneName, long step, double time, CameraState camera, ExportSettings set,
        Core.Scene.RenderSettingsDocument render, DateTime now)
    {
        Directory.CreateDirectory(folder);
        string safe = string.Concat((string.IsNullOrWhiteSpace(sceneName) ? "scene" : sceneName).Select(ch => Path.GetInvalidFileNameChars().Contains(ch) ? '_' : ch));
        string stem = $"{safe}_{now:yyyyMMdd-HHmmss}_step{step}";
        string png = Path.Combine(folder, stem + ".png");
        for (int k = 2; File.Exists(png); k++) png = Path.Combine(folder, $"{stem}_{k}.png");
        WriteTo(png, r, sceneName, step, time, camera, set, render, now);
        return png;
    }

    /// <summary>決めたパスに PNG と同名の JSON を書く (連番用)。</summary>
    public static void WriteTo(string png, ExportResult r, string sceneName, long step, double time, CameraState camera, ExportSettings set,
        Core.Scene.RenderSettingsDocument render, DateTime now)
    {
        var display = ToDisplay(r, render.ToneMapping != "none");
        string tmp = png + ".tmp";
        using (var f = File.Create(tmp)) PngWriter.Write(f, r.Width, r.Height, display, set.Png16 ? 16 : 8);
        File.Move(tmp, png, overwrite: true);
        var meta = new
        {
            scene = sceneName,
            stepIndex = step,
            time,
            camera = new { position = new[] { camera.Position.X, camera.Position.Y, camera.Position.Z },
                rotation = new[] { camera.Rotation.X, camera.Rotation.Y, camera.Rotation.Z, camera.Rotation.W }, fovYDeg = camera.FovYDeg },
            output = new { width = r.Width, height = r.Height, bits = set.Png16 ? 16 : 8, samplesPerPixel = set.SamplesPerPixel, maxBounces = set.MaxBounces,
                precision = "double", tileSize = set.TileSize },
            render = new { exposureEv = render.ExposureEv, autoExposure = render.AutoExposure, exposureScale = r.ExposureScale, toneMapping = render.ToneMapping },
            elapsedSeconds = r.Elapsed.TotalSeconds,
            createdAt = now.ToString("o"),
        };
        File.WriteAllText(Path.ChangeExtension(png, ".json"), JsonSerializer.Serialize(meta, new JsonSerializerOptions { WriteIndented = true }));
    }

    public void Dispose() { }
}
