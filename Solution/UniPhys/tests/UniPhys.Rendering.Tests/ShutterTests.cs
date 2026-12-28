using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

/// <summary>露光の間の複数の時刻を平均した画像。</summary>
public class ShutterTests
{
    private static byte[] Draw(RayTracer tracer, LargeImage image)
    {
        while (image.Next(tracer)) { }
        return image.Result.Rgba;
    }

    [Fact]
    public void A_still_world_looks_the_same_and_a_moving_camera_blurs()
    {
        var scene = SceneSerializer.Load(Path.Combine(AppContext.BaseDirectory, "../../../../../scenes/m2-blocks.uniphys.json"), out _);
        using var devices = new ComputeDevices(cpuOnly: true);
        using var tracer = new RayTracer(devices.AcceleratorFor(DeviceRole.Rendering), _ => null);
        var camera = Camera.Of(scene);
        var moved = camera with { Position = camera.Position + camera.Right * 0.4 };
        var (here, there) = (new LargeImage.Moment(scene, camera, null, null), new LargeImage.Moment(scene, moved, null, null));
        var one = Draw(tracer, new LargeImage(scene, camera, 96, 64));
        var still = Draw(tracer, new LargeImage([here, here], 96, 64));
        Assert.True(one.Zip(still).All(p => Math.Abs(p.First - p.Second) <= 1));
        var other = Draw(tracer, new LargeImage(scene, moved, 96, 64));
        var blurred = Draw(tracer, new LargeImage([here, there], 96, 64));
        // ぶれた画像は、片方だけに球がある画素で、どちらとも違う。
        var between = Enumerable.Range(0, one.Length).Count(i => Math.Abs(one[i] - other[i]) > 20 && blurred[i] > Math.Min(one[i], other[i]) + 5 && blurred[i] < Math.Max(one[i], other[i]) - 5);
        Assert.True(between > 50, $"{between}");
    }
}
