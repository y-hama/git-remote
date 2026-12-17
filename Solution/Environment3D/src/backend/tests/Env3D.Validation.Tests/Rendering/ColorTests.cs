using Env3D.Compute;
using Env3D.Core.Mathematics;
using Env3D.Core.Scene;
using Env3D.Rendering;

namespace Env3D.Validation.Tests.Rendering;

/// <summary>色とスペクトルの検証 (設計 04 §11 の V04-6 ほか)。</summary>
public sealed class ColorTests
{
    // D65 の白 (Y = 1)
    private static readonly Vec3d White = new(0.95047, 1.0, 1.08883);

    private static Vec3d Lab(double x, double y)
    {
        var xyz = new Vec3d(x / y, 1.0, (1 - x - y) / y);
        static double F(double t) => t > 216.0 / 24389 ? Math.Cbrt(t) : (24389.0 / 27 * t + 16) / 116;
        double fx = F(xyz.X / White.X), fy = F(xyz.Y / White.Y), fz = F(xyz.Z / White.Z);
        return new Vec3d(116 * fy - 16, 500 * (fx - fy), 200 * (fy - fz));
    }

    /// <summary>
    /// V04-6: 温度 → 色の表が基準値と一致 (色差 ΔE*ab &lt; 1)。基準は 1nm 間隔・360〜830nm の等色関数で積分したプランク軌跡の色度
    /// (CIE の標準データ、colour-science で計算)。2856K は CIE 標準イルミナント A (x 0.44757, y 0.40745) とも合う。
    /// </summary>
    [Theory]
    [InlineData(1000, 0.652725, 0.344486)]
    [InlineData(1500, 0.585713, 0.393127)]
    [InlineData(2000, 0.526677, 0.413299)]
    [InlineData(2856, 0.447537, 0.407430)]
    [InlineData(3000, 0.436933, 0.404076)]
    [InlineData(4000, 0.380441, 0.376749)]
    [InlineData(5000, 0.345103, 0.351610)]
    [InlineData(6504, 0.313465, 0.323569)]
    [InlineData(8000, 0.295188, 0.304767)]
    [InlineData(10000, 0.280634, 0.288289)]
    [InlineData(20000, 0.256457, 0.257631)]
    [InlineData(40000, 0.247203, 0.244721)]
    public void V04_6_BlackbodyChromaticity(double t, double x, double y)
    {
        var (bx, by) = Blackbody.Chromaticity(t);
        double dE = (Lab(bx, by) - Lab(x, y)).Length;
        Assert.True(dE < 1, $"T={t}: ({bx:F5}, {by:F5}) / 基準 ({x}, {y})、ΔE = {dE:F3}");
        // 表の補間と厳密な積分も一致
        var exact = Blackbody.XyzExact(t);
        double ex = exact.X / (exact.X + exact.Y + exact.Z), ey = exact.Y / (exact.X + exact.Y + exact.Z);
        Assert.True((Lab(bx, by) - Lab(ex, ey)).Length < 0.1);
    }

    [Fact]
    public void IlluminantA_MatchesStandard()
    {
        var (x, y) = Blackbody.Chromaticity(2856);
        Assert.True((Lab(x, y) - Lab(0.44757, 0.40745)).Length < 1);
    }

    [Fact]
    public void Rgb_NormalizedLuminance_AndTrend()
    {
        foreach (double t in new[] { 1500.0, 2700, 5800, 6504, 12000 })
        {
            var c = Blackbody.Rgb(t);
            Assert.Equal(1.0, 0.2126 * c.X + 0.7152 * c.Y + 0.0722 * c.Z, 6);
            Assert.True(c.X >= 0 && c.Y >= 0 && c.Z >= 0);
        }
        // 低温ほど赤く、高温ほど青い。6504K は白に近い (D65 は黒体ではないので数 % ずれる)
        Assert.True(Blackbody.Rgb(2700).X > Blackbody.Rgb(2700).Z * 2);
        Assert.True(Blackbody.Rgb(12000).Z > Blackbody.Rgb(12000).X);
        var w = Blackbody.Rgb(6504);
        Assert.True(Math.Abs(w.X - 1) < 0.08 && Math.Abs(w.Z - 1) < 0.08, $"{w}");
    }

    [Fact]
    public void Aces_IsMonotonicAndBounded()
    {
        float prev = -1;
        for (float x = 0; x < 100; x += 0.01f)
        {
            float v = RayTracer.Aces(x);
            Assert.True(v >= prev && v >= 0 && v <= 1);
            prev = v;
        }
        Assert.Equal(0, RayTracer.Aces(0));
        Assert.True(RayTracer.Aces(1000) > 0.99f);
    }

    /// <summary>自動露出: 一様な空だけの画面は、空の明るさに関係なく中間の灰色 (0.18) になる。</summary>
    [Theory]
    [InlineData(0.01)]
    [InlineData(5000.0)]
    public void AutoExposure_MapsAverageToMiddleGray(double radiance)
    {
        using var dev = ComputeDevice.Create(DevicePreference.Cpu);
        using var rt = new RayTracer(dev.Accelerator);
        var s = new SceneDocument();
        SkyScenes.AddSky(s, radiance);
        s.Render.AutoExposure = true;
        s.Render.ShowGrid = false;
        rt.Render(new RenderRequest(CameraState.Default, 16, 8), new RenderView(0, 0, ScenePrimitives.Build(s, null), 1, RenderEnvironment.Build(s)), new FrameBuffer(16, 8, 0));
        Assert.True(Math.Abs(rt.LastAutoScale * radiance / 0.18 - 1) < 1e-3, $"{rt.LastAutoScale * radiance}");
    }

    /// <summary>光源の色温度は色を変えるが、輝度 (Y) は変えない。</summary>
    /// <summary>
    /// 黒体の光源 (設計 04 §10.1): 強さは全波長の放射量なので、画面の明るさ (Y) は 可視域の ∫B·ȳ / (σT⁴/π) 倍になる。
    /// 電球 (2700K) は赤み、ほとんどが赤外で暗い。
    /// </summary>
    [Fact]
    public void BlackbodyLight_IntensityIsTotalRadiance()
    {
        var s = new SceneDocument();
        var e = new EntityDocument { Id = new Core.Ids.EntityId(1), Name = "l" };
        e.SetComponent(CommonComponents.Light, new LightComponent { Kind = "point", Spectrum = "blackbody", TemperatureK = 2700 });
        s.Entities.Add(e);
        var c = RenderEnvironment.Build(s).Lights[0].Color;
        double sigma = 5.670374419e-8, T = 2700;
        double expected = Blackbody.XyzExact(T).Y / (sigma * Math.Pow(T, 4) / Math.PI);
        double lum = 0.2126 * c.X + 0.7152 * c.Y + 0.0722 * c.Z;
        Assert.True(Math.Abs(lum / expected - 1) < 0.01, $"{lum} / {expected}");
        Assert.True(c.X > c.Z && lum < 0.2);
    }
}
