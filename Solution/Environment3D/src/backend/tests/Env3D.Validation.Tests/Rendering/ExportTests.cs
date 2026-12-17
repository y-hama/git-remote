using System.Buffers.Binary;
using System.IO.Compression;
using Env3D.Compute;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Rendering;
using Env3D.Rendering.Export;

namespace Env3D.Validation.Tests.Rendering;

/// <summary>高解像度出力の検証 (設計 04 §11 の V04-4 ほか)。</summary>
public sealed class ExportTests : IDisposable
{
    private readonly ComputeDevice _dev = ComputeDevice.Create(DevicePreference.Cpu);

    public void Dispose() => _dev.Dispose();

    private static EntityDocument Ent(long id, Vec3d pos, params (string Name, object Value)[] comps)
    {
        var e = new EntityDocument { Id = new EntityId(id), Name = $"e{id}", Transform = new Transform(pos, Quatd.FromAxisAngle(new Vec3d(0, 1, 0), 0.3 * id), new Vec3d(1, 1, 1)) };
        foreach (var (n, v) in comps) e.SetComponent(n, v);
        return e;
    }

    /// <summary>拡散・金属・ガラス・点光源・平行光源・青空のある小さなシーン。</summary>
    private static (RenderView View, CameraState Camera) Scene(Vec3d offset)
    {
        var s = new SceneDocument();
        s.Entities.Add(Ent(1, offset, ("Shape", new ShapeComponent { Kind = "plane" }), ("Material", new MaterialComponent { BaseColor = new Vec3d(0.5, 0.5, 0.45) })));
        s.Entities.Add(Ent(2, offset + new Vec3d(-1, 0.6, 0), ("Shape", new ShapeComponent { Kind = "sphere", Radius = 0.6 }), ("Material", new MaterialComponent { BaseColor = new Vec3d(0.8, 0.2, 0.2), Roughness = 0.4 })));
        s.Entities.Add(Ent(3, offset + new Vec3d(0.4, 0.5, -0.5), ("Shape", new ShapeComponent { Kind = "box" }), ("Material", new MaterialComponent { BaseColor = new Vec3d(0.9, 0.9, 0.9), Metallic = 1, Roughness = 0.2 })));
        s.Entities.Add(Ent(4, offset + new Vec3d(1.3, 0.5, 0.4), ("Shape", new ShapeComponent { Kind = "sphere", Radius = 0.5 }), ("Material", new MaterialComponent { Transmission = 1, Roughness = 0, BaseColor = new Vec3d(1, 1, 1) })));
        s.Entities.Add(Ent(5, offset + new Vec3d(0, 3, 1), ("Light", new LightComponent { Kind = "point", Power = 3000, Radius = 0.2 })));
        var cam = CameraState.LookAt(offset + new Vec3d(0, 2, 5), offset + new Vec3d(0, 0.5, 0), 50);
        return (new RenderView(0, 0, ScenePrimitives.Build(s, null), 1, RenderEnvironment.Build(s)), cam);
    }

    /// <summary>V04-4: 同じシーンを単精度と倍精度で描き、差が単精度の丸め程度 (平均 0.5% 以内)。乱数は同じなので差は精度だけによる。</summary>
    [Fact]
    public void V04_4_SingleVsDouble()
    {
        const int W = 64, H = 40, N = 32;
        var (view, cam) = Scene(Vec3d.Zero);
        using var rt = new RayTracer(_dev.Accelerator);
        var single = rt.RenderPath(new RenderRequest(cam, W, H), view, N);
        var ex = new ImageExporter(_dev.Accelerator);
        var dbl = ex.Render(view, cam, new ExportSettings(W, H, N, 8, TileSize: 16, CausticPhotons: 0)).Linear;
        double diff = 0, mean = 0;
        for (int i = 0; i < W * H * 3; i++) { diff += Math.Abs(single[i] - dbl[i]); mean += dbl[i]; }
        Assert.True(mean > 0);
        Assert.True(diff / mean < 0.005, $"平均の相対差 {diff / mean:P3}");
    }

    /// <summary>
    /// 集光模様 (フォトンマップ): 太陽の下に薄いガラス板を置くと、その下の床の明るさは板の透過率 (約 0.92) 倍。
    /// NEE の影の光線はガラスを通らないので、板の下の直射は経路が太陽の小さな円盤に当たるか、フォトンでしか届かない。
    /// </summary>
    [Fact]
    public void Caustics_GlassSlabTransmitsSunlight()
    {
        static EntityDocument E(long id, Vec3d pos, params (string, object)[] comps)
        {
            var e = new EntityDocument { Id = new EntityId(id), Name = $"e{id}", Transform = new Transform(pos, Quatd.Identity, new Vec3d(1, 1, 1)) };
            foreach (var (n, v) in comps) e.SetComponent(n, v);
            return e;
        }
        double Floor(bool slab, int photons, bool sun = true, bool realtime = false)
        {
            var s = new SceneDocument();
            s.Entities.Add(E(1, Vec3d.Zero, ("Shape", new ShapeComponent { Kind = "plane" }), ("Material", new MaterialComponent { BaseColor = new Vec3d(0.5, 0.5, 0.5), Roughness = 1 })));
            if (slab)
                s.Entities.Add(E(2, new Vec3d(0, 0.6, 0), ("Shape", new ShapeComponent { Kind = "box", HalfExtents = new Vec3d(5, 0.02, 5) }),
                    ("Material", new MaterialComponent { BaseColor = new Vec3d(1, 1, 1), Transmission = 1, Roughness = 0 })));
            s.Entities.Add(E(3, new Vec3d(0, 5, 0), ("Light", new LightComponent { Kind = "directional", Irradiance = sun ? 1000 : 0 })));
            var cam = CameraState.LookAt(new Vec3d(0, 0.3, 1), new Vec3d(0, 0, -1), 30);
            var view = new RenderView(0, 0, ScenePrimitives.Build(s, null), 1, RenderEnvironment.Build(s));
            float[] img;
            if (realtime)
            {
                // 実時間の描画: 静止して 32 標本 (フォトンマップ 2 枚) 足す
                using var rt = new RayTracer(_dev.Accelerator) { CausticPhotons = photons, PathBounces = 4 };
                var req = new RenderRequest(cam, 24, 16);
                var fb = new FrameBuffer(24, 16, 0);
                for (int f = 0; f <= 32; f++) rt.Render(req, view, fb);
                img = rt.AccumulatedLinear();
            }
            else
            {
                var ex = new ImageExporter(_dev.Accelerator);
                img = ex.Render(view, cam, new ExportSettings(24, 16, 16, 4, CausticPhotons: photons)).Linear;
            }
            // 画面の下半分 (板の下の床) の平均の輝度
            double sum = 0; int n = 0;
            for (int y = 10; y < 16; y++)
                for (int x = 4; x < 20; x++) { int i = (y * 24 + x) * 3; sum += 0.2126 * img[i] + 0.7152 * img[i + 1] + 0.0722 * img[i + 2]; n++; }
            return sum / n;
        }
        // 空の光を引いて、太陽の光だけを比べる
        double sky = Floor(false, 0, sun: false), skySlab = Floor(true, 0, sun: false);
        double open = Floor(false, 1 << 18) - sky, under = Floor(true, 1 << 18) - skySlab, old = Floor(true, 0) - skySlab;
        double ratio = under / open;
        Assert.True(ratio > 0.85 && ratio < 1.0, $"板の下 / 板なし (太陽の光) = {ratio:F3} (フォトンなしでは {old / open:F3})");
        Assert.True(old / open < 0.3, $"フォトンなしの比 {old / open:F3}");
        // 実時間の描画 (静止時に足す) でも同じ
        double rtRatio = (Floor(true, 1 << 18, realtime: true) - Floor(true, 0, sun: false, realtime: true)) / (Floor(false, 0, realtime: true) - Floor(false, 0, sun: false, realtime: true));
        Assert.True(rtRatio > 0.85 && rtRatio < 1.0, $"実時間: 板の下 / 板なし (太陽の光) = {rtRatio:F3} (出力 {ratio:F3})");
    }

    /// <summary>タイルの分け方に依らず同じ絵 (乱数は画面全体での画素番号で決まる)。</summary>
    [Fact]
    public void Tiles_DoNotChangeImage()
    {
        var (view, cam) = Scene(Vec3d.Zero);
        var ex = new ImageExporter(_dev.Accelerator);
        var a = ex.Render(view, cam, new ExportSettings(40, 24, 4, TileSize: 16)).Linear;
        var b = ex.Render(view, cam, new ExportSettings(40, 24, 4, TileSize: 256)).Linear;
        Assert.Equal(a, b);
    }

    /// <summary>倍精度の出力は原点から 1e7 離れても同じ絵 (V04-5 の倍精度版)。</summary>
    [Fact]
    public void Double_FarFromOrigin()
    {
        var (v0, c0) = Scene(Vec3d.Zero);
        var (v1, c1) = Scene(new Vec3d(1e7, 0, -1e7));
        var ex = new ImageExporter(_dev.Accelerator);
        var a = ex.Render(v0, c0, new ExportSettings(32, 20, 4)).Linear;
        var b = ex.Render(v1, c1, new ExportSettings(32, 20, 4)).Linear;
        double diff = 0, mean = 0;
        for (int i = 0; i < a.Length; i++) { diff += Math.Abs(a[i] - b[i]); mean += a[i]; }
        Assert.True(diff / mean < 1e-3, $"{diff / mean}");
    }

    [Fact]
    public void Progress_IsMonotonic_AndCancelStops()
    {
        var (view, cam) = Scene(Vec3d.Zero);
        var ex = new ImageExporter(_dev.Accelerator);
        var seen = new List<double>();
        ex.Render(view, cam, new ExportSettings(48, 32, 32, TileSize: 16), new SyncProgress(p => seen.Add(p.Fraction)));
        Assert.Equal(0, seen[0]);
        Assert.Equal(1, seen[^1], 9);
        for (int i = 1; i < seen.Count; i++) Assert.True(seen[i] >= seen[i - 1]);

        using var cts = new CancellationTokenSource();
        int reports = 0;
        Assert.Throws<OperationCanceledException>(() => ex.Render(view, cam, new ExportSettings(48, 32, 64, TileSize: 16),
            new SyncProgress(p => { if (++reports == 3) cts.Cancel(); }), cts.Token));
        Assert.True(reports < 10, "中止がすぐに効かない");
    }

    private sealed class SyncProgress(Action<ExportProgress> a) : IProgress<ExportProgress>
    {
        public void Report(ExportProgress value) => a(value);
    }

    /// <summary>PNG (8/16bit) を読み戻すと同じ値。JSON のメタデータも書かれる。</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Save_PngRoundTrip_AndMetadata(bool png16)
    {
        var (view, cam) = Scene(Vec3d.Zero);
        var ex = new ImageExporter(_dev.Accelerator);
        var set = new ExportSettings(20, 12, 2, Png16: png16);
        var r = ex.Render(view, cam, set);
        string dir = Path.Combine(Path.GetTempPath(), "env3d-export-" + Guid.NewGuid().ToString("N"));
        try
        {
            string png = ImageExporter.Save(r, dir, "検証/シーン", 42, 1.5, cam, set, new RenderSettingsDocument(), new DateTime(2026, 12, 17, 10, 20, 30));
            Assert.EndsWith("検証_シーン_20261217-102030_step42.png", png);
            var (w, h, bits, px) = ReadPng(File.ReadAllBytes(png));
            Assert.Equal((20, 12, png16 ? 16 : 8), (w, h, bits));
            var expect = ImageExporter.ToDisplay(r, true);
            double tol = png16 ? 1.0 / 65535 : 1.0 / 255;
            for (int i = 0; i < expect.Length; i++) Assert.True(Math.Abs(px[i] - expect[i]) <= tol * 0.51 + 1e-6);
            var json = System.Text.Json.JsonDocument.Parse(File.ReadAllText(Path.ChangeExtension(png, ".json"))).RootElement;
            Assert.Equal(42, json.GetProperty("stepIndex").GetInt64());
            Assert.Equal("double", json.GetProperty("output").GetProperty("precision").GetString());
        }
        finally { Directory.Delete(dir, true); }
    }

    private static (int W, int H, int Bits, float[] Px) ReadPng(byte[] data)
    {
        Assert.Equal(0x89, data[0]);
        int p = 8, w = 0, h = 0, bits = 0;
        using var idat = new MemoryStream();
        while (p < data.Length)
        {
            int len = BinaryPrimitives.ReadInt32BigEndian(data.AsSpan(p));
            string type = System.Text.Encoding.ASCII.GetString(data, p + 4, 4);
            var body = data.AsSpan(p + 8, len);
            if (type == "IHDR") { w = BinaryPrimitives.ReadInt32BigEndian(body); h = BinaryPrimitives.ReadInt32BigEndian(body[4..]); bits = body[8]; }
            if (type == "IDAT") idat.Write(body);
            p += 12 + len;
        }
        idat.Position = 0;
        using var z = new ZLibStream(idat, CompressionMode.Decompress);
        using var raw = new MemoryStream();
        z.CopyTo(raw);
        var r = raw.ToArray();
        int bpp = bits / 8 * 3, stride = 1 + w * bpp;
        var px = new float[w * h * 3];
        for (int y = 0; y < h; y++)
            for (int i = 0; i < w * 3; i++)
                px[y * w * 3 + i] = bits == 8 ? r[y * stride + 1 + i] / 255f : BinaryPrimitives.ReadUInt16BigEndian(r.AsSpan(y * stride + 1 + i * 2)) / 65535f;
        return (w, h, bits, px);
    }
}
