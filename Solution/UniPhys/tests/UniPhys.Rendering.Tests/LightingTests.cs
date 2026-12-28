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

    [Fact]
    public void Lighting_settings_are_saved()
    {
        var scene = White("sphere");
        scene = scene with { View = scene.View with { AutoExposure = true, ExposureStops = -1.5, Surroundings = Surroundings.Sky, SurroundingsLux = 1234 } };
        var view = SceneSerializer.Deserialize(SceneSerializer.Serialize(scene)).View;
        Assert.Equal((true, -1.5, Surroundings.Sky, 1234d), (view.AutoExposure, view.ExposureStops, view.Surroundings, view.SurroundingsLux));
    }
}
