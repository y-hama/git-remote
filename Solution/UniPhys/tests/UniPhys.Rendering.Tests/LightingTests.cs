using ILGPU.Algorithms;
using UniPhys.Core;
using UniPhys.Rendering;

namespace UniPhys.Rendering.Tests;

/// <summary>露出、画面の階調の曲線、周りの光。</summary>
public class LightingTests(RayTracerFixture fixture) : IClassFixture<RayTracerFixture>
{
    private static double Linear(byte value) => value / 255.0 is var v && v <= 0.04045 ? v / 12.92 : Math.Pow((v + 0.055) / 1.055, 2.4);

    /// <summary>白いつや消しの物1つのシーン。補助線は出さない。</summary>
    private static Scene White(string shape, Action<List<SceneEdit>>? more = null)
    {
        var id = Guid.NewGuid();
        var edits = new List<SceneEdit>
        {
            new SceneEdit.AddObject(id, "対象", null, [TraitKeys.Shape, TraitKeys.Appearance]),
            new SceneEdit.SetProperty(id, TraitKeys.Shape, "kind", new PropertyValue.Text(shape)),
            new SceneEdit.SetProperty(id, TraitKeys.Appearance, "color", new PropertyValue.Vector(Vector3D.One)),
        };
        if (shape == "box")
            edits.Add(new SceneEdit.SetProperty(id, TraitKeys.Shape, "size", new PropertyValue.Vector(new(20, 20, 0.1))));
        more?.Invoke(edits);
        var scene = SceneEditor.Apply(Scene.Create(), new SceneEdit.Batch([.. edits])).Scene;
        return scene with { View = scene.View with { ShowGrid = false, ShowAxes = false } };
    }

    private static readonly Camera Above = Camera.Of(new FreeCamera(Vector3D.Zero, 3, -Math.PI / 2, Math.PI / 2 - 0.001, 0.5));

    private double Centre(Scene scene, Camera camera) => Linear(fixture.Tracer.Render(scene, camera, 32, 32).Rgba[4 * (16 * 32 + 16)]);

    private static Action<List<SceneEdit>> Sun(double intensity) => e =>
    {
        var lamp = Guid.NewGuid();
        e.Add(new SceneEdit.AddObject(lamp, "太陽", null, [TraitKeys.Light]));
        e.Add(new SceneEdit.SetProperty(lamp, TraitKeys.Light, "kind", new PropertyValue.Text("directional")));
        e.Add(new SceneEdit.SetProperty(lamp, TraitKeys.Light, "intensity", new PropertyValue.Real(intensity)));
    };

    [Theory]
    [InlineData(0.1f)]
    [InlineData(0.76f)]
    [InlineData(0.9f)]
    [InlineData(2f)]
    [InlineData(4f)]
    public void Tone_curve_keeps_dark_light_whitens_highlights_and_can_be_undone(float light)
    {
        var from = new Float3(light, light * 0.5f, light * 0.25f);
        var shown = Film.Tone(from);
        Assert.InRange(shown.X, 0f, 1f);
        // 曲線が縮め始める手前は、そのまま。それより明るいと、白へ近づく。
        if (light <= Film.Shoulder)
        {
            Assert.Equal(light, shown.X, 6);
            Assert.Equal(0.5f, shown.Y / shown.X, 5);
        }
        else
            Assert.InRange(shown.Y / shown.X, 0.5001f, 1f);
        if (light >= Film.White)
            Assert.Equal(1f, shown.X, 5);
        var back = Film.Untoned(shown);
        Assert.Equal(from.X, back.X, light * 1e-3f);
        Assert.Equal(from.Y, back.Y, light * 1e-3f);
    }

    /// <summary>露出が自動なら、照明を何倍に強くしても、同じ画像になる。手で決める露出は、1段ごとに2倍明るく写す。</summary>
    [Fact]
    public void Exposure_follows_the_light_or_the_chosen_stops()
    {
        Image Draw(double intensity, bool auto, double stops)
        {
            var scene = White("box", Sun(intensity));
            return fixture.Tracer.Render(scene with { View = scene.View with { AutoExposure = auto, ExposureStops = stops } }, Above, 32, 32);
        }
        var (weak, strong) = (Draw(0.3, true, 0), Draw(300, true, 0));
        Assert.All(weak.Rgba.Zip(strong.Rgba), p => Assert.InRange(p.First - p.Second, -1, 1));
        var at = 4 * (16 * 32 + 16);
        Assert.Equal(2, Linear(Draw(0.3, false, 1).Rgba[at]) / Linear(Draw(0.3, false, 0).Rgba[at]), 0.03);
        // 露出を手で決めたまま強くすると、画面の最も明るい値になる。
        Assert.Equal(255, Draw(300, false, 0).Rgba[at]);
    }

    /// <summary>どの向きからも同じ明るさの部屋に置いた白い球は、背景と同じ明るさになり、見分けられない（エネルギーの保存）。</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void White_ball_vanishes_in_a_uniform_room(bool indirect)
    {
        var scene = White("sphere");
        // 間接光を描く時は、部屋の光を光の道すじの側で足す。どちらでも同じ明るさになる。
        scene = scene with { View = scene.View with { Surroundings = Surroundings.Room, SurroundingsLux = 250, IndirectLight = indirect } };
        var image = fixture.Tracer.Render(scene, Camera.Of(new FreeCamera(Vector3D.Zero, 4, 0.3, 0.2, 0.8)), 32, 32);
        for (var i = 0; i < 32 * 32; i++)
            Assert.Equal(0.5, Linear(image.Rgba[4 * i]), 0.01);
    }

    /// <summary>曇り空の下で上を向いた面は、指定した照度だけ照らされる。</summary>
    [Fact]
    public void Sky_lights_a_level_floor_with_the_chosen_illuminance()
    {
        var scene = White("box");
        scene = scene with { View = scene.View with { Surroundings = Surroundings.Sky, SurroundingsLux = 250 } };
        Assert.Equal(0.5, Centre(scene, Above), 0.02);
    }

    /// <summary>何も吸わない鏡には、周りの光がそのまま映る。</summary>
    [Fact]
    public void Perfect_mirror_shows_the_surroundings()
    {
        var scene = White("box", e =>
        {
            var id = ((SceneEdit.AddObject)e[0]).Id;
            e.Add(new SceneEdit.SetProperty(id, TraitKeys.Appearance, "finish", new PropertyValue.Text("metal")));
        });
        scene = scene with { View = scene.View with { Surroundings = Surroundings.Room, SurroundingsLux = 250 } };
        Assert.Equal(0.5, Centre(scene, Above), 0.01);
    }

    /// <summary>露出が自動なら、反射率 18% の標準の板は、照明の強さによらず中間の灰色（光の量で 0.18）に写る。</summary>
    [Theory]
    [InlineData(0.05)]
    [InlineData(1)]
    [InlineData(200)]
    public void Grey_card_is_rendered_as_middle_grey(double intensity)
    {
        var scene = White("box", e =>
        {
            var id = ((SceneEdit.AddObject)e[0]).Id;
            e.Add(new SceneEdit.SetProperty(id, TraitKeys.Appearance, "color", new PropertyValue.Vector(Vector3D.One * 0.18)));
            Sun(intensity)(e);
        });
        scene = scene with { View = scene.View with { AutoExposure = true } };
        Assert.Equal(0.18, Centre(scene, Above), 0.004);
    }

    /// <summary>小さく明るい所が偏ってある画像でも、水平な床は指定した照度だけ照らされる（明るい向きを多く選んでも偏らない）。</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Concentrated_panorama_lights_the_floor_with_the_chosen_illuminance(bool indirect)
    {
        const int width = 64, height = 32;
        var folder = Directory.CreateTempSubdirectory();
        try
        {
            var name = $"spot-{indirect}";
            using (var file = File.Create(Path.Combine(folder.FullName, name + ".hdr")))
            {
                file.Write(System.Text.Encoding.ASCII.GetBytes($"#?RADIANCE\n\n-Y {height} +X {width}\n"));
                for (var y = 0; y < height; y++)
                    for (var x = 0; x < width; x++)
                        // 暗い空（0.125）の、天頂に近い所に、明るさ 64 の窓。
                        file.Write(y is >= 5 and < 8 && x is >= 10 and < 14 ? new byte[] { 128, 128, 128, 135 } : [128, 128, 128, 126]);
            }
            Skies.Folders.Enqueue(folder.FullName);
            var scene = White("box");
            scene = scene with { View = scene.View with { Surroundings = Surroundings.Image, SurroundingsImage = name, SurroundingsLux = 250, IndirectLight = indirect } };
            var total = 0.0;
            const int samples = 16;
            Image image = fixture.Tracer.Render(scene, Above, 32, 32);
            for (var i = 1; i < samples; i++)
                image = fixture.Tracer.Refine(i, i == samples - 1, scene, Above, 32, 32) ?? image;
            for (var i = 0; i < 32 * 32; i++)
                total += Linear(image.Rgba[4 * i]);
            Assert.Equal(0.5, total / (32 * 32), 0.01);
        }
        finally
        {
            folder.Delete(true);
        }
    }

    [Theory]
    [InlineData("room-lobby")]
    [InlineData("outdoor-venice")]
    public void Shipped_panoramas_can_be_read(string name)
    {
        var root = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(root!.FullName, "UniPhys.slnx")))
            root = root.Parent;
        var map = RadianceImage.Load(Path.Combine(root.FullName, "scenes", "surroundings", name + ".hdr"));
        Assert.NotNull(map);
        Assert.Equal((512, 256, false), (map.Width, map.Height, name == "outdoor-venice" && map.Uniform));
    }

    /// <summary>太陽の直射と空の照度は、晴れた日の実測の大きさになる（太陽高度 60°、澄んだ空で、直射が約 10 万 lx、空が約 1.7 万 lx）。</summary>
    [Fact]
    public void Clear_day_has_realistic_illuminance()
    {
        Assert.InRange(Daylight.SunLux(Math.PI / 3, 2.5), 95_000, 105_000);
        Assert.InRange(Daylight.SkyLux(Math.PI / 3, 2.5), 16_000, 19_000);
        Assert.Equal(0, Daylight.SunLux(0, 2.5));
    }

    /// <summary>晴れた空でも、露出が自動なら、反射率 18% の板は中間の灰色の近くに写り、空は青い。</summary>
    [Fact]
    public void Clear_sky_is_blue_and_the_grey_card_is_middle_grey()
    {
        var scene = White("box", e => e.Add(new SceneEdit.SetProperty(((SceneEdit.AddObject)e[0]).Id, TraitKeys.Appearance, "color", new PropertyValue.Vector(Vector3D.One * 0.18))));
        scene = scene with { View = scene.View with { Surroundings = Surroundings.Clear, AutoExposure = true, SunElevation = Math.PI / 2 } };
        // 真上に太陽。受光部と板は同じ向きなので、直射と空の分の 18%。地面からの照り返しは、板には届かない。
        Assert.Equal(0.18, Centre(scene, Above), 0.01);
        var up = fixture.Tracer.Render(scene, Camera.Of(new FreeCamera(new(0, 0, 5), 3, 0, -1.2, 0.3)), 8, 8);
        Assert.True(up.Rgba[2] > up.Rgba[0] + 20, $"{up.Rgba[0]} {up.Rgba[1]} {up.Rgba[2]}");
    }

    /// <summary>影だけを受ける面は、物の影の無い所では後ろの周りの光がそのまま写り、物の下では暗くなる。</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Shadow_catcher_shows_the_background_and_only_adds_shadows(bool indirect)
    {
        var card = Guid.Empty;
        var scene = White("box", e =>
        {
            card = ((SceneEdit.AddObject)e[0]).Id;
            e.Add(new SceneEdit.SetProperty(card, TraitKeys.Appearance, "material", new PropertyValue.Text("catcher")));
        });
        scene = scene with { View = scene.View with { Surroundings = Surroundings.Room, SurroundingsLux = 250, IndirectLight = indirect } };
        // 周りの光は 250 lx で、値 0.5。
        Assert.Equal(0.5, Centre(scene, Above), 0.01);
        var ball = Guid.NewGuid();
        var over = SceneEditor.Apply(scene, new SceneEdit.Batch(
        [
            new SceneEdit.AddObject(ball, "球", null, [TraitKeys.Shape, TraitKeys.Appearance]),
            new SceneEdit.SetProperty(ball, TraitKeys.Shape, "kind", new PropertyValue.Text("sphere")),
            new SceneEdit.SetProperty(ball, TraitKeys.Shape, "radius", new PropertyValue.Real(0.5)),
            new SceneEdit.SetPose(ball, new(new(0, 0, 1.6), QuaternionD.Identity)),
        ])).Scene;
        // 球の下の点を、斜めから見る。
        var slant = Camera.Of(new FreeCamera(new(0, 0, 0.1), 2.5, -Math.PI / 2, 0.35, 0.5));
        // 一様な空では、真上の球が隠す割合は（半径 ÷ 中心までの距離）²。
        Assert.Equal(0.5 * (1 - Math.Pow(0.5 / 1.5, 2)), Centre(over, slant), 0.015);
        Assert.Equal(0.5, Centre(scene, slant), 0.01);
    }

    /// <summary>模様は明暗を足すだけで、面の平均の色は変えない。画素より細かい模様は消える。</summary>
    [Theory]
    [InlineData("speckle")]
    [InlineData("rings")]
    public void Pattern_varies_the_surface_around_the_same_average(string pattern)
    {
        (double Mean, double Spread) Draw(double size)
        {
            var scene = White("box", e =>
            {
                var card = ((SceneEdit.AddObject)e[0]).Id;
                e.Add(new SceneEdit.SetProperty(card, TraitKeys.Appearance, "color", new PropertyValue.Vector(new(0.5, 0.5, 0.5))));
                e.Add(new SceneEdit.SetProperty(card, TraitKeys.Appearance, "pattern", new PropertyValue.Text(pattern)));
                e.Add(new SceneEdit.SetProperty(card, TraitKeys.Appearance, "patternSize", new PropertyValue.Real(size)));
                e.Add(new SceneEdit.SetProperty(card, TraitKeys.Appearance, "patternContrast", new PropertyValue.Real(0.6)));
            });
            scene = scene with { View = scene.View with { Surroundings = Surroundings.Room, SurroundingsLux = 250, IndirectLight = false } };
            var image = fixture.Tracer.Render(scene, Above, 64, 64);
            var values = Enumerable.Range(0, 64 * 64).Select(i => Linear(image.Rgba[4 * i])).ToArray();
            var mean = values.Average();
            return (mean, Math.Sqrt(values.Average(v => (v - mean) * (v - mean))));
        }
        // 画素の幅は約 2.4 cm。6 cm の模様は見え、1 mm の模様は平均の色になる。
        var seen = Draw(0.06);
        Assert.Equal(0.25, seen.Mean, 0.005);
        Assert.True(seen.Spread > 0.015, $"{seen.Spread}");
        var fine = Draw(0.001);
        Assert.Equal(0.25, fine.Mean, 0.003);
        Assert.True(fine.Spread < 0.002, $"{fine.Spread}");
    }

    [Fact]
    public void Lighting_settings_are_saved()
    {
        var scene = White("sphere");
        scene = scene with { View = scene.View with { AutoExposure = true, ExposureStops = -1.5, Surroundings = Surroundings.Clear, SurroundingsLux = 1234, SunElevation = 0.3, SunAzimuth = 1, Turbidity = 4, SurroundingsImage = "outdoor-venice", SurroundingsTurn = 2 } };
        var view = SceneSerializer.Deserialize(SceneSerializer.Serialize(scene)).View;
        Assert.Equal((true, -1.5, Surroundings.Clear, 1234d), (view.AutoExposure, view.ExposureStops, view.Surroundings, view.SurroundingsLux));
        Assert.Equal((0.3, 1d, 4d, "outdoor-venice", 2d), (view.SunElevation, view.SunAzimuth, view.Turbidity, view.SurroundingsImage, view.SurroundingsTurn));
    }
}
