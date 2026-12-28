using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

/// <summary>描画の準備の間に出す絵。</summary>
public sealed class PreparationTests
{
    [Fact]
    public void Preview_of_an_empty_scene_shows_the_grid_and_axes_and_matches_the_full_render()
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        var accelerator = devices.AcceleratorFor(DeviceRole.Rendering);
        using var preview = new RayTracer.GuidePreview(accelerator);
        using var tracer = new RayTracer(accelerator, _ => null);
        var scene = Scene.Create();
        var camera = Camera.Of(scene);

        var shown = preview.Render(scene, camera, 320, 180);

        Assert.Contains(Enumerable.Range(0, 320 * 180), i => shown.Rgba[i * 4] > 40);
        Assert.Equal(tracer.Render(scene, camera, 320, 180).Rgba, shown.Rgba);
    }
}
