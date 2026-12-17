using Env3D.Compute;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Rendering;

namespace Env3D.Validation.Tests.Rendering;

/// <summary>スペクトルの検証 (設計 04 §11 の V04-8, V04-9)。</summary>
public sealed class SpectrumTests
{
    private static (double x, double y) Chroma(Vec3d v) => (v.X / (v.X + v.Y + v.Z), v.Y / (v.X + v.Y + v.Z));

    /// <summary>V04-8: RGB → 反射スペクトル → RGB の往復誤差が 1e-3 以内 (灰色は厳密)。</summary>
    [Theory]
    [InlineData(0.8, 0.2, 0.1)]
    [InlineData(0.1, 0.5, 0.9)]
    [InlineData(0.3, 0.3, 0.31)]
    [InlineData(0.9, 0.85, 0.2)]
    [InlineData(0.05, 0.6, 0.3)]
    [InlineData(0.5, 0.5, 0.5)]
    [InlineData(1.0, 1.0, 1.0)]
    [InlineData(0.0, 0.0, 0.0)]
    public void V04_8_RgbRoundTrip(double r, double g, double b)
    {
        var c = new Vec3d(r, g, b);
        var (A, B, C, mode) = Spectra.FitReflectance(c);
        var back = Spectra.ReflRgb(A, B, C, mode);
        Assert.True((back - c).Length < 1e-3, $"{back}");
        // 反射率は全波長で 0〜1
        for (double nm = 380; nm <= 780; nm += 5) Assert.InRange(Spectra.Refl(A, B, C, mode, nm), 0, 1);
    }

    /// <summary>V04-8: 黒体のスペクトルの色度が、別に作った黒体の表 (T05、V04-6 で CIE と照合済み) と一致する。</summary>
    [Theory]
    [InlineData(1500.0)]
    [InlineData(2700.0)]
    [InlineData(5772.0)]
    [InlineData(10000.0)]
    public void V04_8_BlackbodySpectrum_MatchesTable(double t)
    {
        var a = Chroma(Spectra.Xyz(new SpectrumSpec(1, default, t, 0, 0, [])));
        var b = Blackbody.Chromaticity(t);
        Assert.True(Math.Abs(a.x - b.X) < 1e-3 && Math.Abs(a.y - b.Y) < 1e-3, $"{a} / {b}");
        // 強さ 1 = 全波長の放射輝度 1: Y は 可視域の ∫B ȳ / (σT⁴/π)
        double y = Blackbody.XyzExact(t).Y / (5.670374419e-8 * Math.Pow(t, 4) / Math.PI);
        Assert.True(Math.Abs(Spectra.Xyz(new SpectrumSpec(1, default, t, 0, 0, [])).Y / y - 1) < 1e-3);
    }

    /// <summary>V04-9: 589nm の細い輝線の色度は、等色関数の 589nm の値 (単色光) と一致する。</summary>
    [Fact]
    public void V04_9_SodiumLine_Chromaticity()
    {
        var a = Chroma(Spectra.Xyz(new SpectrumSpec(2, default, 0, 589, 0.05, [])));
        double X = Spectra.Cie(0, 589), Y = Spectra.Cie(1, 589), Z = Spectra.Cie(2, 589);
        Assert.True(Math.Abs(a.x - X / (X + Y + Z)) < 1e-3 && Math.Abs(a.y - Y / (X + Y + Z)) < 1e-3, $"{a}");
        // 強さ 1 の輝線の Y は ȳ(589)
        Assert.Equal(Y, Spectra.Xyz(new SpectrumSpec(2, default, 0, 589, 0.05, [])).Y, 3);
    }

    /// <summary>
    /// V04-9: 黒体のスペクトルを比 g でずらすと温度 g·T の黒体になり、明るさは g⁴ 倍 (全放射量)。
    /// 表で指定した光も、ずらすと中心が 1/g 倍の波長へ動く。
    /// </summary>
    [Theory]
    [InlineData(4000.0, 1.5)]
    [InlineData(6000.0, 0.6)]
    public void V04_9_ShiftedBlackbody_IsHotterBlackbody(double t, double g)
    {
        var shifted = Spectra.Xyz(new SpectrumSpec(1, default, t, 0, 0, []), g);
        var hot = Spectra.Xyz(new SpectrumSpec(1, default, g * t, 0, 0, [])) * Math.Pow(g, 4);   // 強さ 1 は σT⁴/π 当たりなので g⁴ を掛ける
        Assert.True((shifted - hot).Length / hot.Length < 1e-3, $"{shifted} / {hot}");
        var table = new SpectrumSpec(3, default, 0, 0, 0, [(598, 0), (600, 1), (602, 0)]);
        var a = Chroma(Spectra.Xyz(table, 1.2));   // 600nm の山が 500nm へ
        var line500 = Chroma(Spectra.Xyz(new SpectrumSpec(2, default, 0, 500, 0.05, [])));
        Assert.True(Math.Abs(a.x - line500.x) < 0.01 && Math.Abs(a.y - line500.y) < 0.01, $"{a} / {line500}");
    }

    [Fact]
    public void Table_ParseAndErrors()
    {
        Assert.Equal([(450.0, 0.2), (550.0, 1.0)], Spectra.ParseTable("550:1, 450:0.2"));
        Assert.Throws<FormatException>(() => Spectra.ParseTable("450-0.2"));
        Assert.Empty(Spectra.ParseTable(" "));
    }

    /// <summary>
    /// V04-8: パストレース (波長ごと) で見た発光面の色が、スペクトルから計算した色 (リアルタイムが使う値) と一致する。
    /// 黒体・RGB・表のそれぞれ。
    /// </summary>
    [Theory]
    [InlineData("blackbody")]
    [InlineData("rgb")]
    [InlineData("table")]
    public void V04_8_PathTracedEmitter_MatchesSpectrumColor(string kind)
    {
        using var dev = ComputeDevice.Create(DevicePreference.Cpu);
        using var rt = new RayTracer(dev.Accelerator);
        var s = new SceneDocument();
        s.Render.DefaultLight = false;
        var e = new EntityDocument { Id = new EntityId(1), Name = "光る球" };
        e.SetComponent(CommonComponents.Shape, new ShapeComponent { Kind = "sphere", Radius = 5 });
        e.SetComponent(CommonComponents.Material, new MaterialComponent { BaseColor = Vec3d.Zero, Metallic = 1 });
        var em = new EmissionComponent
        {
            Spectrum = kind, TemperatureK = 3500, Color = new Vec3d(0.9, 0.4, 0.2), SpectrumTable = "420:0.2, 520:1, 640:0.6, 700:0", Radiance = 1000,
        };
        e.SetComponent(CommonComponents.Emission, em);
        s.Entities.Add(e);
        var view = new RenderView(0, 0, ScenePrimitives.Build(s, null), 1, RenderEnvironment.Build(s));
        var req = new RenderRequest(CameraState.LookAt(new Vec3d(0, 0, 20), Vec3d.Zero, 5), 6, 6);
        var path = rt.RenderPath(req, view, 1024);
        var lin = rt.RenderLinear(req, view);
        var expect = Spectra.Rgb(SpectrumSpec.From(em)) * 1000;
        for (int c = 0; c < 3; c++)
        {
            double mp = 0, ml = 0;
            for (int i = 0; i < 36; i++) { mp += path[i * 3 + c] / 36; ml += lin[i * 3 + c] / 36; }
            Assert.True(Math.Abs(ml / expect[c] - 1) < 1e-4, $"リアルタイム {c}: {ml} / {expect[c]}");
            Assert.True(Math.Abs(mp - expect[c]) < 0.01 * expect.Length, $"パス {c}: {mp} / {expect[c]}");
        }
    }
}
