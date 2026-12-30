using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

public class TemporalTests
{
    private const int Width = 160, Height = 90;

    // 8ビットの画素値の差で比べるので、露出の決め方が変わっても明るさが変わらないように、自動の露出は切る。
    private static Scene Room() => SceneSerializer.Load(Path.Combine(Root(), "scenes", "m2-indirect.uniphys.json"), out _) is var scene
        ? scene with { View = scene.View with { AutoExposure = false, ExposureStops = 0 } } : scene!;

    private static string Root()
    {
        var at = AppContext.BaseDirectory;
        while (!Directory.Exists(Path.Combine(at, "scenes")))
            at = Path.GetDirectoryName(at.TrimEnd(Path.DirectorySeparatorChar))!;
        return at;
    }

    private static double Error(byte[] a, byte[] b) =>
        Math.Sqrt(a.Select((v, i) => (double)(v - b[i]) * (v - b[i])).Average());

    [Fact]
    public void Carried_indirect_light_is_closer_to_the_settled_image_while_the_camera_moves()
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        var accelerator = devices.AcceleratorFor(DeviceRole.Rendering);
        using var carried = new RayTracer(accelerator, _ => null);
        using var alone = new RayTracer(accelerator, _ => null) { Carries = false };
        using var settled = new RayTracer(accelerator, _ => null);
        var scene = Room();
        var home = Camera.Of(scene);
        var camera = home;
        byte[] mixed = [], single = [];
        for (var t = 0; t < 8; t++)
        {
            camera = home with { Position = home.Position + home.Right * (0.02 * t) };
            mixed = carried.Render(scene, camera, Width, Height, smooth: true).Rgba;
            single = alone.Render(scene, camera, Width, Height, smooth: true).Rgba;
        }
        Assert.True(carried.Estimated);
        Assert.False(alone.Estimated);

        settled.Render(scene, camera, Width, Height, smooth: true);
        byte[] reference = [];
        for (var s = 1; s < 64; s++)
            reference = settled.Refine(s, s == 63, scene, camera, Width, Height, smooth: true)?.Rgba ?? reference;
        Assert.True(Error(mixed, reference) < Error(single, reference), $"{Error(mixed, reference)} {Error(single, reference)}");

        // 止まって足し始めると、推定で補った画像は捨てる。足した画像は、前の画を使わずに同じ順で足した画像と同じになる。
        using var fresh = new RayTracer(accelerator, _ => null);
        fresh.Render(scene, camera, Width, Height, smooth: true);
        fresh.Render(scene, camera, Width, Height, smooth: true);
        Assert.True(fresh.Estimated);
        for (var s = 1; s < 4; s++)
        {
            mixed = carried.Refine(s, true, scene, camera, Width, Height, smooth: true)!.Rgba;
            single = fresh.Refine(s, true, scene, camera, Width, Height, smooth: true)!.Rgba;
        }
        Assert.True(Error(mixed, single) < 1, $"{Error(mixed, single)}");
    }

    [Fact]
    public void Earlier_images_are_dropped_when_a_light_changes()
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        using var tracer = new RayTracer(devices.AcceleratorFor(DeviceRole.Rendering), _ => null);
        var scene = Room();
        var camera = Camera.Of(scene);
        tracer.Render(scene, camera, Width, Height, smooth: true);
        tracer.Render(scene, camera, Width, Height, smooth: true);
        Assert.True(tracer.Estimated);
        var changed = scene with { View = scene.View with { AmbientLight = !scene.View.AmbientLight } };
        tracer.Render(changed, camera, Width, Height, smooth: true);
        Assert.False(tracer.Estimated);
    }
}
