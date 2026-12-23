using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

/// <summary>熱い物が出す光。色と明るさを、黒体放射の式と比べる。</summary>
public class GlowTests(AreaLightFixture fixture) : IClassFixture<AreaLightFixture>
{
    private static readonly Guid Hot = Guid.NewGuid(), Floor = Guid.NewGuid();

    private static SceneEdit Set(Guid id, string trait, string key, PropertyValue value) => new SceneEdit.SetProperty(id, trait, key, value);

    private static SceneEdit[] Ball(double radius, double kelvin, double emissivity, double reflected, Vector3D at) =>
    [
        new SceneEdit.AddObject(Hot, "熱い球", null, [TraitKeys.Shape, TraitKeys.Appearance, TraitKeys.Heat]), Set(Hot, TraitKeys.Shape, "kind", new PropertyValue.Text("sphere")),
        Set(Hot, TraitKeys.Shape, "radius", new PropertyValue.Real(radius)), Set(Hot, TraitKeys.Appearance, "color", new PropertyValue.Vector(Vector3D.One * reflected)),
        Set(Hot, TraitKeys.Heat, "temperature", new PropertyValue.Real(kelvin)), Set(Hot, TraitKeys.Heat, "emissivity", new PropertyValue.Real(emissivity)), new SceneEdit.SetPose(Hot, new(at, QuaternionD.Identity)),
    ];

    private static Scene Of(double brightest, bool indirect, params SceneEdit[] edits)
    {
        var scene = SceneEditor.Apply(Scene.Create(SceneScale.Normal), new SceneEdit.Batch([.. edits])).Scene;
        return scene with { View = scene.View with { ShowGrid = false, ShowAxes = false, AmbientLight = false, IndirectLight = indirect, Glow = brightest } };
    }

    private static double Linear(byte value) => value / 255.0 is var v && v <= 0.04045 ? v / 12.92 : Math.Pow((v + 0.055) / 1.055, 2.4);

    private Vector3D Mean(Scene scene, Camera camera, int samples = 1, HeatMap? heat = null)
    {
        const int size = 24;
        var image = fixture.Tracer.Render(scene, camera, size, size, heat: heat);
        for (var i = 1; i < samples; i++)
            image = fixture.Tracer.Refine(i, i == samples - 1, scene, camera, size, size, heat: heat) ?? image;
        double Channel(int c) => Enumerable.Range(0, size * size).Average(i => Linear(image.Rgba[4 * i + c]));
        return new(Channel(0), Channel(1), Channel(2));
    }

    private static readonly Camera Near = Camera.Of(new FreeCamera(default, 3, 0.4, 0.3, 0.05));
    private static double Luminance(Vector3D c) => 0.2126 * c.X + 0.7152 * c.Y + 0.0722 * c.Z;

    /// <summary>黒体の色度は、公表されている黒体軌跡の値と合う。</summary>
    [Theory]
    [InlineData(2000, 0.5267, 0.4133)]
    [InlineData(2856, 0.4476, 0.4074)]
    [InlineData(5000, 0.3451, 0.3516)]
    public void Color_of_a_hot_ball_is_that_of_a_blackbody(double kelvin, double x, double y)
    {
        var c = Mean(Of(kelvin, false, Ball(1, kelvin, 1, 0.5, default)), Near);
        Assert.Equal(1, Math.Max(c.X, Math.Max(c.Y, c.Z)), 0.01);
        var (bigX, bigY, bigZ) = (0.4124 * c.X + 0.3576 * c.Y + 0.1805 * c.Z, Luminance(c), 0.0193 * c.X + 0.1192 * c.Y + 0.9505 * c.Z);
        Assert.Equal(x, bigX / (bigX + bigY + bigZ), 0.01);
        Assert.Equal(y, bigY / (bigX + bigY + bigZ), 0.01);
    }

    /// <summary>明るさは、黒体の光に目の感度を掛けて足した値と、放射率に比例する。温度の分布が渡されれば、その温度を使う。</summary>
    [Fact]
    public void Brightness_follows_temperature_and_emissivity()
    {
        // 明るい所での目の感度は、1.019 exp(−285.4 (λ − 0.559)²) でよく表せる（λ は µm）。
        static double Theory(double kelvin) => Enumerable.Range(380, 400).Sum(nm => DopplerTable.Planck(nm, kelvin) * Math.Exp(-285.4 * Math.Pow(nm / 1000.0 - 0.559, 2)));
        var hot = Luminance(Mean(Of(1500, false, Ball(1, 1500, 1, 0.5, default)), Near));
        Assert.Equal(1, Luminance(Mean(Of(1500, false, Ball(1, 1400, 1, 0.5, default)), Near)) / hot / (Theory(1400) / Theory(1500)), 0.03);
        Assert.Equal(1, Luminance(Mean(Of(1500, false, Ball(1, 1500, 0.4, 0.5, default)), Near)) / hot / 0.4, 0.01);
        var map = new HeatMap(300, 1500, System.Collections.Immutable.ImmutableDictionary<Guid, TemperatureGrid>.Empty.Add(Hot, new(2, 2, 2, -Vector3D.One, Vector3D.One, [.. Enumerable.Repeat(1500f, 8)])));
        Assert.Equal(1, Luminance(Mean(Of(1500, false, Ball(1, 300, 1, 0.5, default)), Near, heat: map)) / hot, 0.01);
        Assert.Equal(0, Mean(Of(1500, false, Ball(1, 300, 1, 0.5, default)), Near).Length, 1e-6);
    }

    /// <summary>同じ温度の壁で囲まれた中では、壁の反射の割合によらず、黒体の明るさになる（キルヒホッフの法則）。</summary>
    [Fact]
    public void Inside_a_closed_hot_room_every_wall_looks_black_body_bright()
    {
        var inside = Camera.Of(new FreeCamera(new(0.4, 0.3, 0.2), 0.5, 0.4, 0.3, 0.1));
        double Seen(double emissivity) => Mean(Of(1600, true, Ball(2, 1500, emissivity, 1 - emissivity, default)), inside, 32).X;
        var black = Seen(1);
        Assert.Equal(1, Seen(0.6) / black, 0.02);
    }

    /// <summary>熱い球の真下の床は、球の光で照らされる。明るさは、反射率 × 球の輝度 ×（半径 ÷ 中心の高さ）²。</summary>
    [Fact]
    public void A_glowing_ball_lights_the_floor()
    {
        const double radius = 0.5, height = 1;
        SceneEdit[] parts =
        [
            .. Ball(radius, 1500, 1, 0, new(0, 0, height)), new SceneEdit.AddObject(Floor, "床", null, [TraitKeys.Shape, TraitKeys.Appearance]), Set(Floor, TraitKeys.Shape, "kind", new PropertyValue.Text("box")),
            Set(Floor, TraitKeys.Shape, "size", new PropertyValue.Vector(new(8, 8, 1))), Set(Floor, TraitKeys.Appearance, "color", new PropertyValue.Vector(Vector3D.One * 0.8)), new SceneEdit.SetPose(Floor, new(new(0, 0, -0.5), QuaternionD.Identity)),
        ];
        var camera = Camera.Of(new FreeCamera(default, 1, 0.3, 0.3, 0.05));
        Assert.Equal(0, Mean(Of(1500, false, parts), camera).Length, 1e-6);
        Assert.Equal(1, Mean(Of(1500, true, parts), camera, 64).X / (0.8 * radius * radius / (height * height)), 0.02);
    }
}
