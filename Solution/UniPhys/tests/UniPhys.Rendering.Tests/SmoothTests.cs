using UniPhys.Compute;
using UniPhys.Core;
using Xunit.Abstractions;

namespace UniPhys.Rendering.Tests;

/// <summary>画面の画像が、光線を十分に増やして描いた画像と、どれだけ違うか。</summary>
public sealed class SmoothTests(ITestOutputHelper output)
{
    private const int Width = 160, Height = 120, Many = 256;

    /// <summary>床の上の、傾けた箱と球。面の光源か、点の光源。</summary>
    private static Scene Room(bool area, bool indirect)
    {
        var edits = new List<SceneEdit>();
        Guid Add(string name, string kind, Vector3D at, Vector3D size, Vector3D color)
        {
            var id = Guid.NewGuid();
            edits.Add(new SceneEdit.AddObject(id, name, null, [TraitKeys.Shape, TraitKeys.Appearance]));
            edits.Add(new SceneEdit.SetProperty(id, TraitKeys.Shape, "kind", new PropertyValue.Text(kind)));
            edits.Add(new SceneEdit.SetProperty(id, TraitKeys.Shape, "size", new PropertyValue.Vector(size)));
            edits.Add(new SceneEdit.SetProperty(id, TraitKeys.Shape, "radius", new PropertyValue.Real(size.X / 2)));
            edits.Add(new SceneEdit.SetProperty(id, TraitKeys.Appearance, "color", new PropertyValue.Vector(color)));
            edits.Add(new SceneEdit.SetPose(id, new(at, QuaternionD.FromAxisAngle(Vector3D.UnitZ, 0.4))));
            return id;
        }
        Add("床", "box", new(0, 0, -0.05), new(6, 6, 0.1), new(0.8, 0.8, 0.8));
        Add("箱", "box", new(-0.4, 0.1, 0.25), new(0.5, 0.5, 0.5), new(0.8, 0.2, 0.1));
        Add("球", "sphere", new(0.45, -0.1, 0.25), new(0.5, 0.5, 0.5), new(0.1, 0.5, 0.8));
        var lamp = Add("灯", "sphere", new(0.5, -1, 1.8), new(0.4, 0.4, 0.4), Vector3D.One);
        edits.Add(new SceneEdit.AddTrait(lamp, TraitKeys.Light));
        edits.Add(new SceneEdit.SetProperty(lamp, TraitKeys.Light, "kind", new PropertyValue.Text(area ? "area" : "point")));
        var scene = SceneEditor.Apply(Scene.Create(), new SceneEdit.Batch([.. edits])).Scene;
        return scene with { View = scene.View with { ShowGrid = false, ShowAxes = false, AmbientLight = false, IndirectLight = indirect } };
    }

    /// <summary>画面の画像と、基準の画像との、画素の値（0〜255）の差の平均と、差が大きい方から 0.5% の所の値。</summary>
    private (double Mean, double Worst) Difference(Scene scene)
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        using var tracer = new RayTracer(devices.AcceleratorFor(DeviceRole.Rendering), _ => null);
        var camera = Camera.Of(new FreeCamera(new(0, 0, 0.2), 3, 0.5, 0.5, 0.8));
        var shown = tracer.Render(scene, camera, Width, Height, smooth: scene.View.Denoise);
        // 基準は、均さずに、画素の中の別の所を通る光線を足して平均する。
        var plain = scene with { View = scene.View with { Denoise = false } };
        tracer.Render(plain, camera, Width, Height);
        Image? image = null;
        for (var k = 1; k < Many; k++)
            image = tracer.Refine(k, k == Many - 1, plain, camera, Width, Height);
        var reference = image!.Rgba;
        var off = Enumerable.Range(0, Width * Height).Select(i => Enumerable.Range(0, 3).Max(c => Math.Abs(shown.Rgba[4 * i + c] - reference[4 * i + c]))).Order().ToArray();
        return (off.Average(), off[off.Length * 995 / 1000]);
    }

    [Theory]
    [InlineData(false, false, 0.6, 16)]
    [InlineData(true, false, 1.5, 20)]
    [InlineData(false, true, 2, 32)]
    public void The_screen_is_close_to_an_image_made_with_many_rays(bool area, bool indirect, double mean, double worst)
    {
        var smooth = Difference(Room(area, indirect));
        var scene = Room(area, indirect);
        var plain = Difference(scene with { View = scene.View with { Denoise = false } });
        output.WriteLine($"均す: 平均 {smooth.Mean:F2}、大きい方 {smooth.Worst:F0}　均さない: 平均 {plain.Mean:F2}、大きい方 {plain.Worst:F0}");
        Assert.True(smooth.Worst < plain.Worst, "均した方が、基準に近い");
        Assert.InRange(smooth.Mean, 0, mean);
        Assert.InRange(smooth.Worst, 0, worst);
    }
}
