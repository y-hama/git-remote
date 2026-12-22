using System.Collections.Immutable;
using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

public sealed class RayTracerFixture : IDisposable
{
    public static readonly Mesh Cube = MeshFile.ParseObj("""
        v -0.5 -0.5 -0.5
        v 0.5 -0.5 -0.5
        v 0.5 0.5 -0.5
        v -0.5 0.5 -0.5
        v -0.5 -0.5 0.5
        v 0.5 -0.5 0.5
        v 0.5 0.5 0.5
        v -0.5 0.5 0.5
        f 4 3 2 1
        f 5 6 7 8
        f 1 2 6 5
        f 3 4 8 7
        f 2 3 7 6
        f 4 1 5 8
        """);

    private readonly ComputeDevices devices = new(cpuOnly: true);

    public RayTracerFixture()
    {
        var bvh = new MeshBvh(Cube);
        Tracer = new(devices.AcceleratorFor(DeviceRole.Rendering), path => path == "cube.obj" ? bvh : null);
    }

    public RayTracer Tracer { get; }

    public void Dispose()
    {
        Tracer.Dispose();
        devices.Dispose();
    }
}

public class RayTracerTests(RayTracerFixture fixture) : IClassFixture<RayTracerFixture>
{
    private static readonly Guid Target = Guid.NewGuid();

    private static Scene With(string shape, Vector3D position = default, Action<List<SceneEdit>>? more = null, SceneScale scale = SceneScale.Normal)
    {
        var edits = new List<SceneEdit>
        {
            new SceneEdit.AddObject(Target, "対象", null, [TraitKeys.Shape]),
            new SceneEdit.SetProperty(Target, TraitKeys.Shape, "kind", new PropertyValue.Text(shape)),
            new SceneEdit.SetPose(Target, new(position, QuaternionD.Identity)),
        };
        more?.Invoke(edits);
        return SceneEditor.Apply(Scene.Create(scale), new SceneEdit.Batch([.. edits])).Scene;
    }

    private static (int Left, int Top, int Right, int Bottom) Bounds(IdBuffer ids)
    {
        var hits = Enumerable.Range(0, ids.Indices.Length).Where(i => ids.Indices[i] >= 0).ToList();
        Assert.NotEmpty(hits);
        return (hits.Min(i => i % ids.Width), hits.Min(i => i / ids.Width), hits.Max(i => i % ids.Width), hits.Max(i => i / ids.Width));
    }

    [Theory]
    [InlineData(256, 144)]
    [InlineData(144, 144)]
    [InlineData(144, 256)]
    public void Sphere_is_round_and_same_size_at_any_aspect_ratio(int width, int height)
    {
        foreach (var scale in Enum.GetValues<SceneScale>())
        {
            var scene = With("sphere", scale: scale);
            var b = Bounds(fixture.Tracer.RenderScene(scene, Camera.Of(scene), width, height).Ids);
            int w = b.Right - b.Left + 1, h = b.Bottom - b.Top + 1;
            Assert.InRange(w - h, -1, 1);
            // 半径 0.5、距離 8、短辺の画角 45° から求めた直径 [画素]。
            var expected = 144 * Math.Tan(Math.Asin(0.5 / 8)) / Math.Tan(Math.PI / 8);
            Assert.InRange(w, expected - 1.5, expected + 1.5);
            Assert.InRange(b.Left + b.Right + 1 - width, -1, 1);
        }
    }

    [Fact]
    public void Image_is_upright_and_not_mirrored()
    {
        // 右手系・Z が上。−Y 側から見ると、+X が右、+Z が上に見える。
        var view = new FreeCamera(Vector3D.Zero, 8, -Math.PI / 2, 0, Math.PI / 4);
        var scene = With("sphere", new(1, 0, 1));
        var b = Bounds(fixture.Tracer.RenderScene(scene, Camera.Of(view), 128, 128).Ids);
        Assert.True(b.Left > 64 && b.Bottom < 64);
    }

    [Fact]
    public void Nearest_object_wins_and_ids_match()
    {
        var front = Guid.NewGuid();
        var scene = With("box", more: e =>
        {
            e.Add(new SceneEdit.AddObject(front, "手前", null, [TraitKeys.Shape]));
            e.Add(new SceneEdit.SetPose(front, new(new(0, -3, 0), QuaternionD.Identity)));
            e.Add(new SceneEdit.SetScale(front, Vector3D.One * 0.3));
        });
        var ids = fixture.Tracer.RenderScene(scene, Camera.Of(new FreeCamera(Vector3D.Zero, 8, -Math.PI / 2, 0, Math.PI / 4)), 128, 128).Ids;
        Assert.Equal(front, ids.At(64, 64));
        Assert.Equal(Target, ids.At(64 + 9, 64));
        Assert.Null(ids.At(0, 0));
        Assert.Null(ids.At(-1, 5));
    }

    [Fact]
    public void Camera_does_not_see_its_own_object()
    {
        var scene = With("sphere", more: e => e.Add(new SceneEdit.AddTrait(Target, TraitKeys.Camera)));
        scene = scene with { View = scene.View with { ActiveCamera = Target } };
        Assert.All(fixture.Tracer.RenderScene(scene, Camera.Of(scene), 32, 32).Ids.Indices, i => Assert.Equal(-1, i));
    }

    [Fact]
    public void Look_at_camera_keeps_target_centered()
    {
        var camera = Guid.NewGuid();
        var scene = With("sphere", new(3, 4, 1), e =>
        {
            e.Add(new SceneEdit.AddObject(camera, "カメラ", null, [TraitKeys.Camera]));
            e.Add(new SceneEdit.SetProperty(camera, TraitKeys.Camera, "follow", new PropertyValue.Text("lookAt")));
            e.Add(new SceneEdit.SetProperty(camera, TraitKeys.Camera, "target", new PropertyValue.Reference(Target)));
        });
        scene = scene with { View = scene.View with { ActiveCamera = camera } };
        Assert.Equal(Target, fixture.Tracer.RenderScene(scene, Camera.Of(scene), 65, 65).Ids.At(32, 32));
    }

    [Fact]
    public void Mesh_cube_matches_box()
    {
        var box = With("box");
        var mesh = With("mesh", more: e => e.Add(new SceneEdit.SetProperty(Target, TraitKeys.Shape, "file", new PropertyValue.Text("cube.obj"))));
        var camera = Camera.Of(box);
        var a = fixture.Tracer.RenderScene(box, camera, 160, 120);
        var b = fixture.Tracer.RenderScene(mesh, camera, 160, 120);
        // 稜線上の画素だけは丸めで違ってよい。
        var different = Enumerable.Range(0, 160 * 120).Count(i => !a.Image.Rgba.AsSpan(4 * i, 4).SequenceEqual(b.Image.Rgba.AsSpan(4 * i, 4)));
        Assert.InRange(different, 0, 20);
    }

    [Fact]
    public void Same_input_gives_same_output()
    {
        var scene = With("torus");
        var camera = Camera.Of(scene);
        var first = fixture.Tracer.RenderScene(scene, camera, 96, 96).Image.Rgba;
        var guides = fixture.Tracer.RenderGuides(scene, camera, 96, 96).Rgba;
        Assert.Equal(first, fixture.Tracer.RenderScene(scene, camera, 96, 96).Image.Rgba);
        Assert.Equal(guides, fixture.Tracer.RenderGuides(scene, camera, 96, 96).Rgba);
    }

    [Fact]
    public void Guides_are_hidden_behind_objects_and_can_be_turned_off()
    {
        var scene = With("sphere", new(0, 0, 0.5));
        var camera = Camera.Of(new FreeCamera(Vector3D.Zero, 8, -Math.PI / 2, 0.3, Math.PI / 4));
        var ids = fixture.Tracer.RenderScene(scene, camera, 128, 128).Ids;
        var guides = fixture.Tracer.RenderGuides(scene, camera, 128, 128).Rgba;
        Assert.Contains(Enumerable.Range(0, 128 * 128), i => guides[4 * i + 3] > 100);
        // 球の中心より上は、手前に補助線が無い。
        var center = Bounds(ids);
        Assert.Equal(0, guides[4 * ((center.Top + 3) * 128 + 64) + 3]);

        var off = scene with { View = scene.View with { ShowGrid = false, ShowAxes = false } };
        Assert.DoesNotContain(fixture.Tracer.RenderGuides(off, camera, 128, 128).Rgba.Where((_, i) => i % 4 == 3), a => a != 0);
    }
}
