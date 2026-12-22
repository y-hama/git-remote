using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

/// <summary>物質の波を表す、もや。</summary>
public sealed class WaveHazeTests : IDisposable
{
    private const int width = 64, height = 48;
    private const double nm = 1e-9;
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private readonly RayTracer tracer;

    public WaveHazeTests() => tracer = new(devices.AcceleratorFor(DeviceRole.Rendering), _ => null);

    public void Dispose()
    {
        tracer.Dispose();
        devices.Dispose();
    }

    /// <summary>真上から見た、厚さ 0.4 nm の板状の波。球を加えると、その高さに置く。</summary>
    private (byte R, byte G, byte B) Center((float Re, float Im) value, float field = 0, double? ball = null)
    {
        var (id, solid) = (Guid.NewGuid(), Guid.NewGuid());
        var scene = SceneEditor.Apply(Scene.Create(SceneScale.Micro), new SceneEdit.AddObject(id, "波", null, [TraitKeys.Wave])).Scene;
        if (ball is { } z)
            scene = SceneEditor.Apply(scene, new SceneEdit.Batch([new SceneEdit.AddObject(solid, "球", null, [TraitKeys.Shape]), new SceneEdit.SetProperty(solid, "shape", "radius", new PropertyValue.Real(0.5 * nm)),
                new SceneEdit.SetPose(solid, new(new(0, 0, z), QuaternionD.Identity))])).Scene;
        scene = scene with { View = scene.View with { ShowAxes = false, ShowGrid = false, AmbientLight = true, FreeCamera = new(Vector3D.Zero, 10 * nm, 0, Math.PI / 2 * 0.999, 0.8) } };
        var wave = new WaveField(Pose.Identity, new(4 * nm, 4 * nm, 0.4 * nm), 8, 8, 1, [.. Enumerable.Repeat(value, 64)], field == 0 ? [] : [.. Enumerable.Repeat(field, 64)]);
        var image = tracer.Render(scene, Camera.Of(scene), width, height, surfaces: new Dictionary<Guid, Surface> { [id] = new(new([], [], 0), []) { Wave = wave } });
        // 波の外の画素は黒いまま。
        Assert.Equal(0, image.Rgba[0] + image.Rgba[1] + image.Rgba[2]);
        var i = 4 * (height / 2 * width + width / 2);
        return (image.Rgba[i], image.Rgba[i + 1], image.Rgba[i + 2]);
    }

    private static byte Shown(double light) => (byte)Math.Round(255 * (1.055 * Math.Pow(light, 1 / 2.4) - 0.055));

    /// <summary>濃さは密度と厚さで決まり、色は位相で決まる。</summary>
    [Fact]
    public void Opacity_follows_density_and_color_follows_phase()
    {
        // 密度が最大の所を真っすぐ通ると、光学的な厚さは 3。
        var full = Center((1, 0));
        Assert.InRange(full.R, Shown(1 - Math.Exp(-3)) - 1, Shown(1 - Math.Exp(-3)) + 1);
        Assert.InRange(full.G, Shown(0.25 * (1 - Math.Exp(-3))) - 1, Shown(0.25 * (1 - Math.Exp(-3))) + 1);
        Assert.Equal(full.G, full.B);
        // 振幅が半分なら、密度は 1/4。
        var thin = Center((0.5f, 0));
        Assert.InRange(thin.R, Shown(1 - Math.Exp(-0.75)) - 1, Shown(1 - Math.Exp(-0.75)) + 1);
        // 位相を 1/3 周させると、赤が緑に入れ替わる。
        var turned = Center((-0.5f, 0.8660254f));
        Assert.InRange(turned.G - full.R, -1, 1);
        Assert.InRange(turned.R - full.G, -1, 1);
        Assert.Equal((0, 0, 0), Center((0, 0)));
    }

    /// <summary>力の場は灰色に見える。手前の物体は波を隠し、奥の物体は波を透かして見える。</summary>
    [Fact]
    public void Solids_and_fields_mix_with_the_wave_in_depth_order()
    {
        var gray = Center((0, 0), 1);
        Assert.True(gray.R > 40 && gray.R == gray.G && gray.G == gray.B);
        var alone = Center((0, 0), 0, 2 * nm);
        Assert.Equal(alone, Center((1, 0), 0, 2 * nm));
        var behind = Center((0.5f, 0), 0, -2 * nm);
        var wave = Center((0.5f, 0));
        Assert.True(behind.G > wave.G + 20 && behind.R > wave.R);
        Assert.True(behind.G < Center((0, 0), 0, -2 * nm).G);
    }

    /// <summary>画素より細かい模様も、光線を増やすと、画素を細かく分けて描いた画像の平均に近づく。</summary>
    [Fact]
    public void Fine_pattern_converges_to_the_average_inside_each_pixel()
    {
        const int fineness = 8, w = 24, h = 18, cells = 64;
        var id = Guid.NewGuid();
        var scene = SceneEditor.Apply(Scene.Create(SceneScale.Micro), new SceneEdit.AddObject(id, "波", null, [TraitKeys.Wave])).Scene;
        scene = scene with { View = scene.View with { ShowAxes = false, ShowGrid = false, AmbientLight = true, FreeCamera = new(Vector3D.Zero, 10 * nm, 0.3, 1, 0.8) } };
        var values = Enumerable.Range(0, cells * cells).Select(i => (MathF.Cos(i % cells * 0.8f), MathF.Sin(i % cells * 0.8f) * MathF.Cos(i / cells * 0.5f))).ToArray();
        var surfaces = new Dictionary<Guid, Surface> { [id] = new(new([], [], 0), []) { Wave = new(Pose.Identity, new(6 * nm, 6 * nm, 0.4 * nm), cells, cells, 1, values, []) } };
        var camera = Camera.Of(scene);
        var fine = tracer.Render(scene, camera, w * fineness, h * fineness, surfaces: surfaces).Rgba;
        var image = tracer.Render(scene, camera, w, h, surfaces: surfaces);
        for (var k = 1; k < 64; k++)
            image = tracer.Refine(k, true, scene, camera, w, h, surfaces: surfaces)!;
        double Light(byte v) => v / 255.0 <= 0.04045 ? v / 255.0 / 12.92 : Math.Pow((v / 255.0 + 0.055) / 1.055, 2.4);
        var (square, lit) = (0.0, 0);
        for (var y = 0; y < h; y++)
        for (var x = 0; x < w; x++)
        for (var c = 0; c < 3; c++)
        {
            var sum = 0.0;
            for (var j = 0; j < fineness * fineness; j++)
                sum += Light(fine[4 * ((y * fineness + j / fineness) * w * fineness + x * fineness + j % fineness) + c]);
            var mean = sum / (fineness * fineness);
            square += Math.Pow(Light(image.Rgba[4 * (y * w + x) + c]) - mean, 2);
            lit += mean > 0.05 ? 1 : 0;
        }
        Assert.True(lit > 200);
        Assert.InRange(Math.Sqrt(square / (w * h * 3)), 0, 0.01);
    }

    /// <summary>2つの波は、位相によらず物体ごとの色で描き分け、重なった所では色が混ざる。</summary>
    [Fact]
    public void Two_waves_are_drawn_in_their_own_colors()
    {
        (byte, byte, byte) Pixel((float, float) first, (float, float) second)
        {
            Guid[] ids = [Guid.NewGuid(), Guid.NewGuid()];
            var scene = Scene.Create(SceneScale.Micro);
            foreach (var (id, color) in ids.Zip((Vector3D[])[new(1, 0, 0), new(0, 0, 1)]))
                scene = SceneEditor.Apply(scene, new SceneEdit.Batch([new SceneEdit.AddObject(id, "波", null, [TraitKeys.Wave, TraitKeys.Appearance]), new SceneEdit.SetProperty(id, "appearance", "color", new PropertyValue.Vector(color))])).Scene;
            scene = scene with { View = scene.View with { ShowAxes = false, ShowGrid = false, AmbientLight = true, FreeCamera = new(Vector3D.Zero, 10 * nm, 0, 1.57, 0.8) } };
            var surfaces = ids.Zip([first, second]).ToDictionary(p => p.First, p => new Surface(new([], [], 0), []) { Wave = new(Pose.Identity, new(4 * nm, 4 * nm, 0.4 * nm), 8, 8, 1, [.. Enumerable.Repeat(p.Second, 64)], []) });
            var image = tracer.Render(scene, Camera.Of(scene), width, height, surfaces: surfaces).Rgba;
            var i = 4 * (height / 2 * width + width / 2);
            return (image[i], image[i + 1], image[i + 2]);
        }
        var full = Shown(1 - Math.Exp(-3));
        Assert.Equal((full, (byte)0, (byte)0), Pixel((1, 0), (0, 0)));
        Assert.Equal((full, (byte)0, (byte)0), Pixel((0, 1), (0, 0)));
        Assert.Equal(((byte)0, (byte)0, full), Pixel((0, 0), (-1, 0)));
        var (red, _, blue) = Pixel((1, 0), (0, 1));
        Assert.Equal(red, blue);
        Assert.True(red > 0 && red < full);
    }
}
