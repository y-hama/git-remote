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

    /// <summary>補助線を消した画像。背景は黒で、物体は必ず黒より明るい。</summary>
    private Image Plain(Scene scene, Camera camera, int width, int height) =>
        fixture.Tracer.Render(scene with { View = scene.View with { ShowGrid = false, ShowAxes = false } }, camera, width, height);

    private static bool IsObject(Image image, int i) => image.Rgba[4 * i] + image.Rgba[4 * i + 1] + image.Rgba[4 * i + 2] > 0;

    private static (int Left, int Top, int Right, int Bottom) Bounds(Image image)
    {
        var hits = Enumerable.Range(0, image.Width * image.Height).Where(i => IsObject(image, i)).ToList();
        Assert.NotEmpty(hits);
        return (hits.Min(i => i % image.Width), hits.Min(i => i / image.Width), hits.Max(i => i % image.Width), hits.Max(i => i / image.Width));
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
            var b = Bounds(Plain(scene, Camera.Of(scene), width, height));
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
        var b = Bounds(Plain(scene, Camera.Of(view), 128, 128));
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
        var camera = Camera.Of(new FreeCamera(Vector3D.Zero, 8, -Math.PI / 2, 0, Math.PI / 4));
        Guid? At(int x, int y) => fixture.Tracer.Pick(scene, camera, 128, 128, x, y);
        Assert.Equal(front, At(64, 64));
        Assert.Equal(Target, At(64 + 9, 64));
        Assert.Null(At(0, 0));
        Assert.Null(At(-1, 5));
    }

    [Fact]
    public void Camera_does_not_see_its_own_object()
    {
        var scene = With("sphere", more: e => e.Add(new SceneEdit.AddTrait(Target, TraitKeys.Camera)));
        scene = scene with { View = scene.View with { ActiveCamera = Target } };
        var image = Plain(scene, Camera.Of(scene), 32, 32);
        Assert.DoesNotContain(Enumerable.Range(0, 32 * 32), i => IsObject(image, i));
    }

    [Theory]
    [InlineData("attitude", null, 0, 5, 0)]   // 既定は +Y（緑）
    [InlineData("attitude", "+x", 5, 0, 0)]
    [InlineData("attitude", "-x", -5, 0, 0)]
    [InlineData("attitude", "-y", 0, -5, 0)]
    [InlineData("attitude", "+z", 0, 0, 5)]
    [InlineData("attitude", "-z", 0, 0, -5)]
    [InlineData("lookAt", null, 0, 5, 0)]   // 対象を選ぶまでは軸に従う
    [InlineData("point", null, 3, -2, 1)]
    public void Camera_looks_along_the_chosen_direction(string follow, string? axis, double x, double y, double z)
    {
        // 回した姿勢でも、軸はオブジェクトと一緒に回り、点はワールド座標のまま。
        var pose = new Pose(new(1, 2, 3), QuaternionD.FromAxisAngle(new Vector3D(1, 2, 3).Normalized(), 0.8));
        var local = new Vector3D(x, y, z);
        var seen = follow == "point" ? local : pose.Position + pose.Rotation.Rotate(local);
        var camera = Guid.NewGuid();
        var scene = With("sphere", seen, e =>
        {
            e.Add(new SceneEdit.AddObject(camera, "カメラ", null, [TraitKeys.Camera]));
            e.Add(new SceneEdit.SetPose(camera, pose));
            e.Add(new SceneEdit.SetProperty(camera, TraitKeys.Camera, "follow", new PropertyValue.Text(follow)));
            e.Add(new SceneEdit.SetProperty(camera, TraitKeys.Camera, "point", new PropertyValue.Vector(seen)));
            if (axis is not null)
                e.Add(new SceneEdit.SetProperty(camera, TraitKeys.Camera, "axis", new PropertyValue.Text(axis)));
        });
        scene = scene with { View = scene.View with { ActiveCamera = camera } };
        var view = Camera.Of(scene);
        Assert.Equal(Target, fixture.Tracer.Pick(scene, view, 65, 65, 32, 32));
        Assert.True((Vector3D.Cross(view.Right, view.Up) + view.Forward).Length < 1e-12, "左右が反転している");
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
        Assert.Equal(Target, fixture.Tracer.Pick(scene, Camera.Of(scene), 65, 65, 32, 32));
    }

    [Fact]
    public void Mesh_cube_matches_box()
    {
        var box = With("box");
        var mesh = With("mesh", more: e => e.Add(new SceneEdit.SetProperty(Target, TraitKeys.Shape, "file", new PropertyValue.Text("cube.obj"))));
        var camera = Camera.Of(box);
        var a = Plain(box, camera, 160, 120);
        var b = Plain(mesh, camera, 160, 120);
        // 稜線上の画素だけは丸めで違ってよい。
        var different = Enumerable.Range(0, 160 * 120).Count(i => !a.Rgba.AsSpan(4 * i, 4).SequenceEqual(b.Rgba.AsSpan(4 * i, 4)));
        Assert.InRange(different, 0, 20);
    }

    [Fact]
    public void Without_preview_light_only_placed_lights_illuminate()
    {
        Scene Dark(Scene s) => s with { View = s.View with { PreviewLight = false } };
        var scene = Dark(With("sphere"));
        var camera = Camera.Of(new FreeCamera(Vector3D.Zero, 8, -Math.PI / 2, 0, Math.PI / 4));
        var image = Plain(scene, camera, 64, 64);
        Assert.DoesNotContain(Enumerable.Range(0, 64 * 64), i => IsObject(image, i));

        // +X 側の点光源だけなら、右半分だけが明るい。
        var lamp = Guid.NewGuid();
        image = Plain(Dark(With("sphere", more: e =>
        {
            e.Add(new SceneEdit.AddObject(lamp, "照明", null, [TraitKeys.Light]));
            e.Add(new SceneEdit.SetPose(lamp, new(new(100, 0, 0), QuaternionD.Identity)));
        })), camera, 64, 64);
        Assert.True(IsObject(image, 32 * 64 + 34));
        Assert.False(IsObject(image, 32 * 64 + 29));
    }

    [Fact]
    public void Same_input_gives_same_output()
    {
        var scene = With("torus");
        var camera = Camera.Of(scene);
        var first = fixture.Tracer.Render(scene, camera, 96, 96).Rgba;
        Assert.Equal(first, fixture.Tracer.Render(scene, camera, 96, 96, reuse: new byte[96 * 96 * 4]).Rgba);
    }

    [Fact]
    public void Guides_are_hidden_behind_objects_and_can_be_turned_off()
    {
        var scene = With("sphere", new(0, 0, 0.5));
        var camera = Camera.Of(new FreeCamera(Vector3D.Zero, 8, -Math.PI / 2, 0.3, Math.PI / 4));
        var plain = Plain(scene, camera, 128, 128);
        var guided = fixture.Tracer.Render(scene, camera, 128, 128);
        bool Changed(int i) => !plain.Rgba.AsSpan(4 * i, 4).SequenceEqual(guided.Rgba.AsSpan(4 * i, 4));
        Assert.Contains(Enumerable.Range(0, 128 * 128), i => !IsObject(plain, i) && Changed(i));
        // 球の中心より上は、手前に補助線が無い。
        Assert.False(Changed((Bounds(plain).Top + 3) * 128 + 64));
    }
}
