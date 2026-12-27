using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

/// <summary>映る面（金属、つや）。反射の割合と、映る面を経て届く光を、理論と比べる。</summary>
public sealed class MirrorTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private readonly RayTracer tracer;

    public MirrorTests() => tracer = new(devices.AcceleratorFor(DeviceRole.Rendering), _ => null);

    public void Dispose()
    {
        tracer.Dispose();
        devices.Dispose();
    }

    private static SceneEdit Set(Guid id, string trait, string key, double value) => new SceneEdit.SetProperty(id, trait, key, new PropertyValue.Real(value));
    private static SceneEdit Set(Guid id, string trait, string key, string value) => new SceneEdit.SetProperty(id, trait, key, new PropertyValue.Text(value));
    private static SceneEdit Set(Guid id, string trait, string key, Vector3D value) => new SceneEdit.SetProperty(id, trait, key, new PropertyValue.Vector(value));

    private static IEnumerable<SceneEdit> Box(Guid id, Vector3D at, Vector3D size, Vector3D color, string finish) =>
    [
        new SceneEdit.AddObject(id, "板", null, [TraitKeys.Shape, TraitKeys.Appearance]),
        Set(id, TraitKeys.Shape, "kind", "box"), Set(id, TraitKeys.Shape, "size", size),
        Set(id, TraitKeys.Appearance, "color", color), Set(id, TraitKeys.Appearance, "finish", finish),
        new SceneEdit.SetPose(id, new(at, QuaternionD.Identity)),
    ];

    private static IEnumerable<SceneEdit> Lamp(Guid id, string kind, Vector3D at, double radius, double intensity) =>
    [
        new SceneEdit.AddObject(id, "照明", null, [TraitKeys.Shape, TraitKeys.Light]),
        Set(id, TraitKeys.Shape, "radius", radius), Set(id, TraitKeys.Light, "kind", kind), Set(id, TraitKeys.Light, "intensity", intensity),
        new SceneEdit.SetPose(id, new(at, QuaternionD.Identity)),
    ];

    private static Scene Build(bool indirect, params IEnumerable<SceneEdit>[] parts)
    {
        var scene = SceneEditor.Apply(Scene.Create(), new SceneEdit.Batch([.. parts.SelectMany(p => p)])).Scene;
        return scene with { View = scene.View with { ShowGrid = false, ShowAxes = false, AmbientLight = false, IndirectLight = indirect } };
    }

    private static double Linear(byte value) => value / 255.0 is var v && v <= 0.04045 ? v / 12.92 : Math.Pow((v + 0.055) / 1.055, 2.4);

    /// <summary>正面の板に、カメラの後ろの光る球が映る。明るさは、球の明るさ × 反射の割合。</summary>
    [Theory]
    // 金属の正面の反射率は、色そのもの。
    [InlineData("metal", 0.6, 0.5, 0.3)]
    // 屈折率 1.5 の塗膜は、正面で 4% を返す。
    [InlineData("glossy", 0, 5, 0.2)]
    public void Front_face_reflects_the_expected_share(string finish, double color, double lamp, double expected)
    {
        var scene = Build(false,
            Box(Guid.NewGuid(), new(0, 0.25, 0), new(6, 0.5, 6), Vector3D.One * color, finish),
            Lamp(Guid.NewGuid(), "point", new(0, -12, 0), 1, lamp));
        var image = tracer.Render(scene, Camera.Of(new FreeCamera(Vector3D.Zero, 8, -Math.PI / 2, 0, 0.1)), 33, 33);
        Assert.Equal(expected, Linear(image.Rgba[4 * (16 * 33 + 16)]), 0.005);
    }

    /// <summary>鏡の壁の横の床は、鏡の向こうに同じ光源をもう1つ置いた時と同じ明るさになる（間接光の道すじ）。</summary>
    [Fact]
    public void Mirror_lights_the_floor_like_a_second_lamp()
    {
        Guid floor = Guid.NewGuid(), wall = Guid.NewGuid(), lamp = Guid.NewGuid();
        var ground = Box(floor, new(0, 0, -0.05), new(6, 6, 0.1), Vector3D.One * 0.8, "matte").ToList();
        double Floor(Scene scene, int samples)
        {
            // 床の、鏡の手前の所を真上から見る。
            var camera = Camera.Of(new FreeCamera(new(0, -0.5, 0), 3, -Math.PI / 2, Math.PI / 2 - 0.001, 0.15));
            var image = tracer.Render(scene, camera, 24, 24);
            for (var i = 1; i < samples; i++)
                image = tracer.Refine(i, i == samples - 1, scene, camera, 24, 24) ?? image;
            return Enumerable.Range(0, 24 * 24).Average(i => Linear(image.Rgba[4 * i]));
        }
        var mirrored = Floor(Build(true, ground, Box(wall, new(0, 0.05, 1.5), new(6, 0.1, 3), Vector3D.One, "metal"), Lamp(lamp, "area", new(0, -1, 1), 0.3, 0.05)), 64);
        var twin = Floor(Build(false, ground, Lamp(lamp, "area", new(0, -1, 1), 0.3, 0.05), Lamp(Guid.NewGuid(), "area", new(0, 1, 1), 0.3, 0.05)), 64);
        var alone = Floor(Build(false, ground, Lamp(lamp, "area", new(0, -1, 1), 0.3, 0.05)), 64);
        Assert.True(twin > alone * 1.2, $"{twin} {alone}");
        Assert.InRange(mirrored / twin, 0.97, 1.03);
    }

    /// <summary>向かい合った鏡でも、光線は決まった回数で終わる。</summary>
    [Fact]
    public void Facing_mirrors_end()
    {
        var scene = Build(false,
            Box(Guid.NewGuid(), new(0, 0.25, 0), new(6, 0.5, 6), Vector3D.One, "metal"),
            Box(Guid.NewGuid(), new(0, -10, 0), new(6, 0.5, 6), Vector3D.One, "metal"));
        var image = tracer.Render(scene, Camera.Of(new FreeCamera(Vector3D.Zero, 8, -Math.PI / 2, 0, 0.1)), 9, 9);
        Assert.Equal(0, image.Rgba[4 * 40]);
    }
}
