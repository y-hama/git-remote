using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

/// <summary>自分で光る星の描画。</summary>
public sealed class StarGlowTests : IDisposable
{
    private const int width = 96, height = 64;
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private readonly RayTracer tracer;
    private readonly Guid stars = Guid.NewGuid();

    public StarGlowTests() => tracer = new(devices.AcceleratorFor(DeviceRole.Rendering), _ => null);

    public void Dispose()
    {
        tracer.Dispose();
        devices.Dispose();
    }

    /// <summary>真上から見下ろす、赤い星だけのシーン。</summary>
    private (Scene Scene, Dictionary<Guid, Surface> Surfaces) Place(params Vector3D[] places)
    {
        var scene = SceneEditor.Apply(Scene.Create(SceneScale.Macro), new SceneEdit.Batch([new SceneEdit.AddObject(stars, "星", null, [TraitKeys.Stars, TraitKeys.Appearance]), new SceneEdit.SetProperty(stars, TraitKeys.Appearance, "color", new PropertyValue.Vector(new(1, 0, 0)))])).Scene;
        scene = scene with { View = scene.View with { ShowAxes = false, ShowGrid = false, FreeCamera = new(Vector3D.Zero, 10, -Math.PI / 2, Math.PI / 2 * 0.999, 0.8) } };
        return (scene, new() { [stars] = StarField.Draw((SceneObject)scene.Nodes[stars], places) });
    }

    private static int Red(Image image, int x, int y) => image.Rgba[4 * (y * image.Width + x)];

    [Fact]
    public void Star_shines_at_its_place_without_any_light()
    {
        var (scene, surfaces) = Place([new(0, 0, 0)]);
        var (with, without) = (tracer.Render(scene, Camera.Of(scene), width, height, surfaces: surfaces), tracer.Render(scene, Camera.Of(scene), width, height));
        Assert.InRange(Red(with, width / 2, height / 2) - Red(without, width / 2, height / 2), 60, 255);
        Assert.Equal(Red(without, 10, 10), Red(with, 10, 10));
        // 緑は変わらない。
        Assert.Equal(without.Rgba[4 * (height / 2 * width + width / 2) + 1], with.Rgba[4 * (height / 2 * width + width / 2) + 1]);
    }

    [Fact]
    public void Farther_star_is_fainter_and_a_body_in_front_hides_it()
    {
        int Peak(double z, bool ball)
        {
            var (scene, surfaces) = Place([new(0, 0, z)]);
            var id = Guid.NewGuid();
            if (ball)
                scene = SceneEditor.Apply(scene, new SceneEdit.Batch([new SceneEdit.AddObject(id, "球", null, [TraitKeys.Shape]), new SceneEdit.SetPose(id, new(new(0, 0, 2), QuaternionD.Identity)), new SceneEdit.SetProperty(id, TraitKeys.Shape, "radius", new PropertyValue.Real(1))])).Scene;
            var (lit, plain) = (tracer.Render(scene, Camera.Of(scene), width, height, surfaces: surfaces), tracer.Render(scene, Camera.Of(scene), width, height));
            return Red(lit, width / 2, height / 2) - Red(plain, width / 2, height / 2);
        }
        Assert.InRange(Peak(-10, false), 5, Peak(0, false) - 20);
        Assert.Equal(0, Peak(0, true));
        Assert.True(Peak(5, true) > 60);
    }

    /// <summary>帯に分けて描いても、同じ画像になる。</summary>
    [Fact]
    public void Bands_join_without_a_seam()
    {
        var dice = new Random(3);
        var (scene, surfaces) = Place([.. Enumerable.Range(0, 500).Select(_ => new Vector3D(dice.NextDouble() * 8 - 4, dice.NextDouble() * 8 - 4, dice.NextDouble()))]);
        var bands = new LargeImage(scene, Camera.Of(scene), width, height, surfaces: surfaces, bandRays: width * 7);
        while (bands.Next(tracer))
        {
        }
        Assert.Equal(tracer.Render(scene, Camera.Of(scene), width, height, surfaces: surfaces).Rgba, bands.Result.Rgba);
    }

    [Fact]
    public void Click_on_a_star_selects_its_group()
    {
        var (scene, surfaces) = Place(new(0, 0, 0), new(3, 3, 0));
        // 当たり判定の球は、集まりの大きさで決まる。
        scene = SceneEditor.Apply(scene, new SceneEdit.SetProperty(stars, TraitKeys.Stars, "radius", new PropertyValue.Real(1))).Scene;
        surfaces[stars] = StarField.Draw((SceneObject)scene.Nodes[stars], surfaces[stars].Vertices);
        Assert.Equal(stars, tracer.Pick(scene, Camera.Of(scene), width, height, width / 2, height / 2, surfaces));
        Assert.Null(tracer.Pick(scene, Camera.Of(scene), width, height, 2, 2, surfaces));
    }
}
