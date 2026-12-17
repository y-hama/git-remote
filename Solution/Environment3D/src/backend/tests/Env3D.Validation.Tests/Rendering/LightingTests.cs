using Env3D.Compute;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Rendering;

namespace Env3D.Validation.Tests.Rendering;

/// <summary>光源・空の検証 (設計 04 §11 の V04-2 ほか)。</summary>
public sealed class LightingTests : IDisposable
{
    private readonly ComputeDevice _dev = ComputeDevice.Create(DevicePreference.Cpu);
    private readonly RayTracer _rt;
    private const int W = 33, H = 33;

    public LightingTests() => _rt = new RayTracer(_dev.Accelerator);

    public void Dispose()
    {
        _rt.Dispose();
        _dev.Dispose();
    }

    private static EntityDocument Plane(double albedo) => Ent(1, new Transform(Vec3d.Zero, Quatd.Identity, new Vec3d(1, 1, 1)),
        ("Shape", new ShapeComponent { Kind = "plane" }), ("Material", new MaterialComponent { BaseColor = new Vec3d(albedo, albedo, albedo), Roughness = 1 }));

    private static EntityDocument Ent(long id, Transform t, params (string Name, object Value)[] comps)
    {
        var e = new EntityDocument { Id = new EntityId(id), Name = $"e{id}", Transform = t };
        foreach (var (n, v) in comps) e.SetComponent(n, v);
        return e;
    }

    private static SceneDocument BlackScene()
    {
        var s = new SceneDocument();
        s.Render.Sky = "color";
        s.Render.SkyColor = Vec3d.Zero;
        s.Render.DefaultLight = false;
        return s;
    }

    /// <summary>画面中央の画素の放射輝度 (緑)。カメラは真上から見下ろす。</summary>
    private float CenterRadiance(SceneDocument scene, double camHeight = 0.5)
    {
        var cam = CameraState.LookAt(new Vec3d(0.0, camHeight, 1e-6), Vec3d.Zero, 10);
        var view = new RenderView(0, 0, ScenePrimitives.Build(scene, null), 1, RenderEnvironment.Build(scene));
        var lin = _rt.RenderLinear(new RenderRequest(cam, W, H), view);
        int c = (H / 2 * W + W / 2) * 3;
        return lin[c + 1];
    }

    /// <summary>
    /// 材質の反射 (BRDF) の基準値: 拡散 (1-Fv)·反射率/π と、誘電体 (F0 = 0.04) の GGX の鏡面 (粗さ 1)。
    /// 描画器と同じ式を倍精度で書いたもの。nh, nl, nv, vh は法線・光・視線・中間ベクトルの内積。
    /// </summary>
    private static double Brdf(double albedo, double nh, double nl, double nv, double vh)
    {
        double a = 1, a2 = 1, d = nh * nh * (a2 - 1) + 1;
        double D = a2 / (Math.PI * d * d), k = a / 2;
        double G = nl / (nl * (1 - k) + k) * (nv / (nv * (1 - k) + k));
        double F = 0.04 + 0.96 * Math.Pow(1 - vh, 5);
        double Fv = 0.04 + 0.96 * Math.Pow(1 - nv, 5);
        return (1 - Fv) * albedo / Math.PI + D * G / (4 * nl * nv) * F;
    }

    /// <summary>V04-2: 点光源の逆二乗則。距離 r の真下の面の放射輝度 = BRDF × (Φ/4π)/r² (相対誤差 0.1%)。</summary>
    [Fact]
    public void V04_2_PointLight_InverseSquare()
    {
        const double albedo = 0.5, power = 2000;
        var results = new List<(double R, double L)>();
        foreach (double r in new[] { 1.0, 2.0, 4.0, 8.0 })
        {
            var scene = BlackScene();
            scene.Entities.Add(Plane(albedo));
            scene.Entities.Add(Ent(2, new Transform(new Vec3d(0, r, 0), Quatd.Identity, new Vec3d(1, 1, 1)),
                ("Light", new LightComponent { Kind = "point", Power = power })));
            double L = CenterRadiance(scene, Math.Min(0.5, r * 0.5));
            double expected = Brdf(albedo, 1, 1, 1, 1) * power / (4 * Math.PI) / (r * r);
            Assert.True(Math.Abs(L / expected - 1) < 1e-3, $"r={r}: {L} / 期待 {expected}");
            results.Add((r, L));
        }
        double k0 = results[0].L * results[0].R * results[0].R;
        foreach (var (r, L) in results) Assert.True(Math.Abs(L * r * r / k0 - 1) < 1e-3, $"r={r} で L·r² がずれる");
    }

    /// <summary>平行光源: 斜め θ から放射照度 E で照らした面は BRDF × E cosθ (ランバートの余弦則)。</summary>
    [Theory]
    [InlineData(0.0)]
    [InlineData(60.0)]
    public void Directional_LambertCosine(double thetaDeg)
    {
        const double albedo = 0.8, E = 1000;
        var scene = BlackScene();
        scene.Entities.Add(Plane(albedo));
        var rot = Quatd.FromAxisAngle(new Vec3d(0, 0, 1), thetaDeg * Math.PI / 180);
        scene.Entities.Add(Ent(2, new Transform(new Vec3d(0, 5, 0), rot, new Vec3d(1, 1, 1)), ("Light", new LightComponent { Kind = "directional", Irradiance = E })));
        double L = CenterRadiance(scene);
        double th = thetaDeg * Math.PI / 180;
        // 視線は真上、光は θ。中間ベクトルは θ/2
        double expected = Brdf(albedo, Math.Cos(th / 2), Math.Cos(th), 1, Math.Cos(th / 2)) * E * Math.Cos(th);
        Assert.True(Math.Abs(L / expected - 1) < 1e-3, $"{L} / 期待 {expected}");
    }

    /// <summary>スポットライト: 外角の外は暗い、内角の内は点光源と同じ。</summary>
    [Fact]
    public void Spot_Cone()
    {
        var scene = BlackScene();
        scene.Entities.Add(Plane(0.5));
        scene.Entities.Add(Ent(2, new Transform(new Vec3d(0, 2, 0), Quatd.Identity, new Vec3d(1, 1, 1)),
            ("Light", new LightComponent { Kind = "spot", Power = 1000, InnerAngleDeg = 10, OuterAngleDeg = 20 })));
        double inside = CenterRadiance(scene);
        Assert.True(Math.Abs(inside / (Brdf(0.5, 1, 1, 1, 1) * 1000 / (4 * Math.PI) / 4) - 1) < 1e-3, $"{inside}");
        // 光を 45° 傾けると真下は外角 (20°) の外
        scene.Entities[1].Transform = new Transform(new Vec3d(0, 2, 0), Quatd.FromAxisAngle(new Vec3d(1, 0, 0), Math.PI / 4), new Vec3d(1, 1, 1));
        Assert.Equal(0, CenterRadiance(scene));
    }

    /// <summary>一様な空 (放射輝度 Ls) の下の上向きの拡散面は 反射率 × Ls (遮るものがないとき)。環境光の立方体の積分の確認。</summary>
    [Fact]
    public void UniformSky_DiffuseEqualsAlbedoTimesSky()
    {
        var scene = BlackScene();
        scene.Render.SkyColor = new Vec3d(1, 1, 1);
        scene.Render.SkyIntensity = 50;
        scene.Entities.Add(Plane(0.7));
        double L = CenterRadiance(scene);
        // 平面の上半球だけが空 (下半球は平面自身の裏) なので、上向き法線の環境光は 50 (立方体の +Y 成分)
        Assert.True(Math.Abs(L / (0.96 * 0.7 * 50) - 1) < 1e-2, $"{L}");   // 垂直に見ると Fv = 0.04
    }

    /// <summary>光源がなく確認用の光も切ると、黒い空では何も見えない (何もない空間)。</summary>
    [Fact]
    public void NoLight_BlackSky_IsBlack()
    {
        var scene = BlackScene();
        scene.Entities.Add(Plane(0.8));
        Assert.Equal(0, CenterRadiance(scene));
    }

    [Fact]
    public void Hdr_RoundTrip_FlatAndRle()
    {
        // 幅 8 (RLE) と幅 3 (平坦) の両方を作って読む
        foreach (int w in new[] { 8, 3 })
        {
            using var ms = new MemoryStream();
            var head = System.Text.Encoding.ASCII.GetBytes($"#?RADIANCE\nFORMAT=32-bit_rle_rgbe\n\n-Y 2 +X {w}\n");
            ms.Write(head);
            for (int y = 0; y < 2; y++)
            {
                if (w >= 8)
                {
                    ms.Write([2, 2, 0, (byte)w]);
                    // 各チャネル: 全部同じ値の連続 (128 + w, 値)
                    byte[] ch = [128, 64, 32, (byte)(129 + y)];
                    foreach (var v in ch) { ms.WriteByte((byte)(128 + w)); ms.WriteByte(v); }
                }
                else
                    for (int x = 0; x < w; x++) ms.Write([128, 64, 32, (byte)(129 + y)]);
            }
            ms.Position = 0;
            var (iw, ih, rgb) = HdrImage.Load(ms);
            Assert.Equal((w, 2), (iw, ih));
            // 128 × 2^(129-136) = 1.0
            Assert.Equal(1.0f, rgb[0]); Assert.Equal(0.5f, rgb[1]); Assert.Equal(0.25f, rgb[2]);
            Assert.Equal(2.0f, rgb[(w + 0) * 3]);
        }
    }

    [Fact]
    public void RenderSettingsEdit_UndoRestores()
    {
        var scene = new SceneDocument();
        var edit = new SetRenderSettingsEdit(new RenderSettingsDocument { Sky = "stars", ExposureEv = 2, ShowGrid = false });
        edit.Apply(scene);
        Assert.Equal("stars", scene.Render.Sky);
        Assert.False(scene.Render.ShowGrid);
        edit.Revert(scene);
        Assert.Equal("procedural", scene.Render.Sky);
        Assert.True(scene.Render.ShowGrid);
        Assert.Throws<SceneEditException>(() => new SetRenderSettingsEdit(new RenderSettingsDocument { ExposureEv = double.NaN }).Apply(scene));
    }

    /// <summary>星空: 星 (明るい点) と暗い背景があり、値は有限。画像の空はファイルがなければ通知して単色の扱いになる。</summary>
    [Fact]
    public void StarsAndMissingImage()
    {
        var scene = BlackScene();
        scene.Render.Sky = "stars";
        var cam = CameraState.LookAt(new Vec3d(0, 0, 0), new Vec3d(0, 1, -1), 60);
        var lin = _rt.RenderLinear(new RenderRequest(cam, 200, 120), new RenderView(0, 0, [], 1, RenderEnvironment.Build(scene)));
        Assert.All(lin.Where((_, i) => i < 200 * 120 * 3), v => Assert.True(float.IsFinite(v) && v >= 0));
        float max = lin.Take(200 * 120 * 3).Max();
        int bright = lin.Take(200 * 120 * 3).Count(v => v > max * 0.2f);
        Assert.True(max > 0.01f && bright > 3 && bright < 200 * 120 * 3 / 20, $"最大 {max}、明るい画素 {bright}");

        string? err = null;
        _rt.SkyError += m => err = m;
        scene.Render.Sky = "image";
        scene.Render.SkyImage = "存在しない.hdr";
        scene.Render.SkyColor = new Vec3d(0.5, 0.5, 0.5);
        var lin2 = _rt.RenderLinear(new RenderRequest(cam, 8, 8), new RenderView(0, 0, [], 2, RenderEnvironment.Build(scene, Path.GetTempPath())));
        Assert.NotNull(err);
        Assert.Equal(0.5f, lin2[0], 5);
    }
}
