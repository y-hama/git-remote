using System.Collections.Immutable;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

/// <summary>球の集まりとして描く粒子と、容器の枠。</summary>
public sealed class BallTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private readonly RayTracer tracer;

    public BallTests() => tracer = new(devices.AcceleratorFor(DeviceRole.Rendering), _ => null);

    public void Dispose()
    {
        tracer.Dispose();
        devices.Dispose();
    }

    private static (Scene Scene, Guid Id) With(params string[] traits)
    {
        var id = Guid.NewGuid();
        var scene = SceneEditor.Apply(Scene.Create(SceneScale.Micro), new SceneEdit.AddObject(id, "物体", null, [.. traits])).Scene;
        return (scene with { View = scene.View with { ShowAxes = false, ShowGrid = false, AmbientLight = true } }, id);
    }

    /// <summary>多くの球を BVH で探しても、1つずつ調べて最も手前に当たる球と同じ色になる。</summary>
    [Fact]
    public void Nearest_ball_is_found_among_many()
    {
        var (scene, id) = With(TraitKeys.Shape, TraitKeys.Particles);
        var random = new Random(3);
        Vector3D[] centers = [.. Enumerable.Range(0, 600).Select(_ => new Vector3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5) * 5e-9)];
        const double radius = 0.2e-9;
        // 前半は赤、後半は緑。
        var cloud = new Surface(new([], [], 0), centers) { Balls = [new(300, radius, new(1, 0, 0)), new(300, radius, new(0, 1, 0))] };
        var camera = Camera.Of(scene);
        const int width = 80, height = 60;
        var image = tracer.Render(scene, camera, width, height, surfaces: new Dictionary<Guid, Surface> { [id] = cloud });
        var view = new CameraData(camera, width, height);
        var (hits, wrong) = (0, 0);
        for (var i = 0; i < width * height; i++)
        {
            var (x, y) = view.Center(i);
            var f = view.Direction(x, y);
            var d = new Vector3D(f.X, f.Y, f.Z);
            var (best, found) = (double.PositiveInfinity, -1);
            for (var k = 0; k < centers.Length; k++)
            {
                var to = centers[k] - camera.Position;
                var along = Vector3D.Dot(to, d);
                var h = radius * radius - (to - d * along).Length * (to - d * along).Length;
                if (h > 0 && along - Math.Sqrt(h) < best)
                    (best, found) = (along - Math.Sqrt(h), k);
            }
            var (red, green) = (image.Rgba[4 * i], image.Rgba[4 * i + 1]);
            hits += found >= 0 ? 1 : 0;
            if ((red > 0, green > 0) != (found is >= 0 and < 300, found >= 300))
                wrong++;
        }
        Assert.True(hits > 1000);
        // 輪郭ちょうどの画素は、FP32 の丸めで変わりうる。
        Assert.InRange(wrong, 0, 3);
        Assert.Contains(id, Enumerable.Range(0, width).Select(x => tracer.Pick(scene, camera, width, height, x, height / 2, new Dictionary<Guid, Surface> { [id] = cloud })));
    }

    /// <summary>容器は縁だけが見え、中は透けて見える。</summary>
    [Fact]
    public void Container_shows_only_its_edges()
    {
        var (scene, id) = With(TraitKeys.Container);
        const int width = 160, height = 120;
        var image = tracer.Render(scene, Camera.Of(scene), width, height);
        var lit = Enumerable.Range(0, width * height).Count(i => image.Rgba[4 * i] > 0);
        Assert.InRange(lit, 200, width * height / 10);
        Assert.Equal(0, image.Rgba[4 * (height / 2 * width + width / 2 + 3)]);
        Assert.Contains((Guid?)id, Enumerable.Range(0, width).Select(x => tracer.Pick(scene, Camera.Of(scene), width, height, x, height / 2)));
    }
}
