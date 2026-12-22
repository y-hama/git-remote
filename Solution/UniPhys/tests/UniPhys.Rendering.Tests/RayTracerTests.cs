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

    /// <summary>補助線を消した画像。背景は黒で、環境光があれば物体は必ず黒より明るい。</summary>
    private Image Plain(Scene scene, Camera camera, int width, int height, bool ambient = true) =>
        fixture.Tracer.Render(scene with { View = scene.View with { ShowGrid = false, ShowAxes = false, AmbientLight = ambient } }, camera, width, height);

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

    [Theory]
    [InlineData(1, 1)]
    [InlineData(101, 67)]
    [InlineData(257, 3)]
    public void Every_pixel_is_drawn_at_any_image_size(int width, int height)
    {
        // CPU では画素をまとめて描くため、まとまりの数で割り切れない大きさでも端まで描けることを確かめる。
        var scene = With("box", more: e => e.Add(new SceneEdit.SetScale(Target, new(1000, 1, 1000))));
        var image = Plain(scene, Front, width, height);
        Assert.All(Enumerable.Range(0, width * height), i => Assert.True(IsObject(image, i)));
    }

    /// <summary>帯に分けて描いた画像は、一度に描いた画像とすべての画素が一致する。継ぎ目は無い。</summary>
    [Fact]
    public void Image_drawn_in_bands_equals_the_whole()
    {
        var scene = With("sphere");
        scene = scene with { View = scene.View with { ShowAxes = true, ShowGrid = true, AmbientLight = true } };
        var camera = Camera.Of(scene);
        var whole = fixture.Tracer.Render(scene, camera, 200, 120);
        var bands = new LargeImage(scene, camera, 200, 120, bandRays: 200 * 7);
        var count = 1;
        while (bands.Next(fixture.Tracer))
            count++;
        Assert.Equal(18, count);
        Assert.Equal(whole.Rgba, bands.Result.Rgba);
    }

    /// <summary>1画素を分けて描いても、物体の大きさ、面の明るさ、補助線の濃さは変わらず、輪郭だけが滑らかになる。</summary>
    [Fact]
    public void Supersampling_smooths_edges_only()
    {
        var scene = With("sphere");
        scene = scene with { View = scene.View with { ShowAxes = false, ShowGrid = true, AmbientLight = true } };
        var camera = Camera.Of(scene);
        Image Draw(int samples)
        {
            var image = new LargeImage(scene, camera, 240, 160, samples);
            while (image.Next(fixture.Tracer)) { }
            return image.Result;
        }
        var (rough, fine) = (Draw(1), Draw(4));
        var differences = Enumerable.Range(0, rough.Rgba.Length).Select(i => Math.Abs(rough.Rgba[i] - fine.Rgba[i])).ToArray();
        Assert.InRange(differences.Average(), 0.01, 2.5);
        Assert.InRange(Math.Abs(rough.Rgba.Average(b => b) - fine.Rgba.Average(b => b)), 0, 0.5);
        var middle = (80 * 240 + 120) * 4;
        Assert.InRange(differences[middle], 0, 1);
        Assert.True(differences.Max() > 40);
    }

    /// <summary>縦横比を変えても、元の範囲がすべて入り、縮尺の基準の側は変わらない。</summary>
    [Theory]
    [InlineData(1280, 720, 1)]
    [InlineData(1280, 720, 9.0 / 16)]
    [InlineData(1280, 720, 21.0 / 9)]
    [InlineData(600, 900, 16.0 / 9)]
    [InlineData(600, 900, 2.0 / 3)]
    public void Contained_view_covers_the_original_range(int width, int height, double aspect)
    {
        var camera = Camera.Of(Scene.Create(SceneScale.Normal));
        var (w, h) = aspect >= 1 ? (3840, (int)Math.Round(3840 / aspect)) : ((int)Math.Round(3840 * aspect), 3840);
        var wide = camera.Contain(width, height, aspect);
        Assert.Equal((camera.Position, camera.Forward, camera.Up), (wide.Position, wide.Forward, wide.Up));
        var (x, y) = (camera.PixelSize(width, height) * width, camera.PixelSize(width, height) * height);
        var (x1, y1) = (wide.PixelSize(w, h) * w, wide.PixelSize(w, h) * h);
        Assert.True(x1 >= x * 0.999 && y1 >= y * 0.999);
        Assert.InRange(Math.Min(x1 / x, y1 / y), 0.999, 1.001);
    }

    [Fact]
    public void Thick_torus_is_drawn_to_its_outer_edge()
    {
        var scene = With("torus", more: e =>
        {
            e.Add(new SceneEdit.SetProperty(Target, TraitKeys.Shape, "majorRadius", new PropertyValue.Real(1)));
            e.Add(new SceneEdit.SetProperty(Target, TraitKeys.Shape, "minorRadius", new PropertyValue.Real(0.95)));
        });
        var b = Bounds(Plain(scene, Front, 200, 200));
        // 外側の半径 1.95、距離 8、画角 45° から求めた幅 [画素]。
        var expected = 200 * Math.Tan(Math.Asin(1.95 / 8)) / Math.Tan(Math.PI / 8);
        Assert.InRange(b.Right - b.Left + 1, expected - 2, expected + 2);
    }

    /// <summary>変形した表面は元の形の代わりに描かれ、選択も描かれた位置で決まる。</summary>
    [Fact]
    public void Deformed_surface_replaces_the_shape()
    {
        var scene = With("box");
        var camera = Camera.Of(scene);
        var layout = new SurfaceLayout(RayTracerFixture.Cube.Triangles, [.. RayTracerFixture.Cube.Triangles.Select(_ => (-1, -1, -1))], 0);
        Dictionary<Guid, Surface> Moved(Func<Vector3D, Vector3D> move) => new() { [Target] = new(layout, [.. RayTracerFixture.Cube.Vertices.Select(move)]) };
        Image Draw(IReadOnlyDictionary<Guid, Surface>? surfaces) =>
            fixture.Tracer.Render(scene with { View = scene.View with { ShowGrid = false, ShowAxes = false, AmbientLight = true } }, camera, 160, 120, surfaces: surfaces);
        int Different(Image a, Image b) => Enumerable.Range(0, 160 * 120).Count(i => !a.Rgba.AsSpan(4 * i, 4).SequenceEqual(b.Rgba.AsSpan(4 * i, 4)));

        // 変形していなければ、元の形と同じ絵になる。稜線上の画素だけは丸めで違ってよい。
        var plain = Draw(null);
        Assert.InRange(Different(plain, Draw(Moved(p => p))), 0, 20);
        // 同じ三角形のまま頂点だけを動かし、別の大きさの箱と比べる。
        var tall = With("box", more: e => e.Add(new SceneEdit.SetScale(Target, new(0.5, 1, 2))));
        var expected = Plain(tall, camera, 160, 120);
        var stretched = Moved(p => new(p.X * 0.5, p.Y, p.Z * 2));
        Assert.InRange(Different(expected, Draw(stretched)), 0, 20);
        Assert.True(Different(plain, expected) > 200);
        Assert.InRange(Different(plain, Draw(null)), 0, 0);

        var away = Moved(p => p + new Vector3D(0, 0, 2));
        var top = Bounds(Draw(away));
        Assert.Equal(Target, fixture.Tracer.Pick(scene, camera, 160, 120, (top.Left + top.Right) / 2, (top.Top + top.Bottom) / 2, away));
        Assert.Null(fixture.Tracer.Pick(scene, camera, 160, 120, 80, 60, away));
        Assert.Equal(Target, fixture.Tracer.Pick(scene, camera, 160, 120, 80, 60));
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

    private static readonly Camera Front = Camera.Of(new FreeCamera(Vector3D.Zero, 8, -Math.PI / 2, 0, Math.PI / 4));

    private static void AddLamp(List<SceneEdit> e, Vector3D position, params string[] more)
    {
        var lamp = Guid.NewGuid();
        e.Add(new SceneEdit.AddObject(lamp, "照明", null, [TraitKeys.Light, .. more]));
        e.Add(new SceneEdit.SetPose(lamp, new(position, QuaternionD.Identity)));
    }

    /// <summary>環境光を無効にして、手前（−Y 側）から見た画像。</summary>
    private Image Lit(string shape, Action<List<SceneEdit>>? more = null) => Plain(With(shape, more: more), Front, 64, 64, ambient: false);

    [Fact]
    public void Without_ambient_light_only_light_sources_illuminate()
    {
        var dark = Lit("sphere");
        Assert.DoesNotContain(Enumerable.Range(0, 64 * 64), i => IsObject(dark, i));
        // +X 側の点光源だけなら、右半分だけが明るい。
        var side = Lit("sphere", e => AddLamp(e, new(20, 0, 0)));
        Assert.True(IsObject(side, 32 * 64 + 34));
        Assert.False(IsObject(side, 32 * 64 + 29));
    }

    [Fact]
    public void Ambient_light_shows_every_side()
    {
        foreach (var (azimuth, elevation) in new[] { (0.0, 0.0), (2, 0.5), (4, -1.4), (1, 1.4) })
        {
            var image = Plain(With("sphere"), Camera.Of(new FreeCamera(Vector3D.Zero, 8, azimuth, elevation, Math.PI / 4)), 64, 64);
            Assert.All(Enumerable.Range(0, 64 * 64).Where(i => IsObject(image, i)), i => Assert.True(image.Rgba[4 * i] > 80));
        }
    }

    [Fact]
    public void Objects_cast_shadows_and_light_falls_with_the_square_of_distance()
    {
        static double Linear(Image image) => Math.Pow((image.Rgba[4 * (32 * 64 + 32)] / 255.0 + 0.055) / 1.055, 2.4);
        // 直方体の手前の面（y = −0.5）を、正面の光源で照らす。
        var near = Linear(Lit("box", e => AddLamp(e, new(0, -10.5, 0))));
        var far = Linear(Lit("box", e => AddLamp(e, new(0, -20.5, 0))));
        Assert.InRange(near, 0.8 * 0.25 * 0.95, 0.8 * 0.25 * 1.05);   // 5 m の2倍の距離なので 1/4
        Assert.InRange(near / far, 3.6, 4.4);

        var blocked = Lit("box", e =>
        {
            AddLamp(e, new(0, -10.5, 5));
            var wall = Guid.NewGuid();
            e.Add(new SceneEdit.AddObject(wall, "壁", null, [TraitKeys.Shape]));
            e.Add(new SceneEdit.SetPose(wall, new(new(0, -5.5, 2.5), QuaternionD.Identity)));
        });
        Assert.False(IsObject(blocked, 32 * 64 + 32));
    }

    [Theory]
    [InlineData("sphere")]
    [InlineData("box")]
    [InlineData("cylinder")]
    [InlineData("cone")]
    [InlineData("torus")]
    [InlineData("mesh")]
    public void Lit_surfaces_do_not_shadow_themselves(string shape)
    {
        // 視点と同じ位置の光源なら、見えている面はすべて照らされる。
        var image = Lit(shape, e =>
        {
            if (shape == "mesh")
                e.Add(new SceneEdit.SetProperty(Target, TraitKeys.Shape, "file", new PropertyValue.Text("cube.obj")));
            e.Add(new SceneEdit.SetPose(Target, new(Vector3D.Zero, QuaternionD.FromAxisAngle(new Vector3D(1, 2, 3).Normalized(), 0.8))));
            AddLamp(e, Front.Position);
        });
        var scene = With(shape, more: e =>
        {
            if (shape == "mesh")
                e.Add(new SceneEdit.SetProperty(Target, TraitKeys.Shape, "file", new PropertyValue.Text("cube.obj")));
            e.Add(new SceneEdit.SetPose(Target, new(Vector3D.Zero, QuaternionD.FromAxisAngle(new Vector3D(1, 2, 3).Normalized(), 0.8))));
        });
        var visible = Plain(scene, Front, 64, 64);
        // 輪郭の画素は光がかすめるだけなので、わずかな違いを許す。
        Assert.InRange(Enumerable.Range(0, 64 * 64).Count(i => IsObject(visible, i) != IsObject(image, i)), 0, 2);
    }

    [Fact]
    public void Object_with_a_point_light_glows_and_does_not_block_its_own_light()
    {
        var image = Lit("sphere", e => AddLamp(e, new(2, 0, 0), TraitKeys.Shape));
        Assert.True(IsObject(image, 32 * 64 + 32 + 4));    // 対象の右側
        Assert.True(image.Rgba[4 * (32 * 64 + 32 + 19)] > 250);   // 光る球
    }

    /// <summary>45°傾けた厚さ 0.5 m のガラス板の向こうにある光る球が、理論の分だけずれ、反射と吸収の分だけ暗く見える。</summary>
    [Fact]
    public void Glass_plate_shifts_and_dims_what_is_behind_it()
    {
        const double thickness = 0.5, index = 1.5, brightness = 0.5;
        var share = new Vector3D(1, 0.5, 0.2);
        var tilt = Math.PI / 4;
        Image Look(string material)
        {
            var scene = With("box", more: e =>
            {
                e.Add(new SceneEdit.SetProperty(Target, TraitKeys.Shape, "size", new PropertyValue.Vector(new(6, thickness, 6))));
                e.Add(new SceneEdit.SetPose(Target, new(material == "clear" ? Vector3D.Zero : new(0, 50, 0), QuaternionD.FromAxisAngle(Vector3D.UnitZ, tilt))));
                e.Add(new SceneEdit.AddTrait(Target, TraitKeys.Appearance));
                e.Add(new SceneEdit.SetProperty(Target, TraitKeys.Appearance, "material", new PropertyValue.Text(material)));
                e.Add(new SceneEdit.SetProperty(Target, TraitKeys.Appearance, "index", new PropertyValue.Real(index)));
                e.Add(new SceneEdit.SetProperty(Target, TraitKeys.Appearance, "transmission", new PropertyValue.Vector(share)));
                var lamp = Guid.NewGuid();
                e.Add(new SceneEdit.AddObject(lamp, "光る球", null, [TraitKeys.Shape, TraitKeys.Light]));
                e.Add(new SceneEdit.SetProperty(lamp, TraitKeys.Shape, "radius", new PropertyValue.Real(0.2)));
                e.Add(new SceneEdit.SetProperty(lamp, TraitKeys.Light, "intensity", new PropertyValue.Real(brightness)));
                e.Add(new SceneEdit.SetPose(lamp, new(new(0, 4, 0), QuaternionD.Identity)));
            });
            return Plain(scene, Camera.Of(new FreeCamera(Vector3D.Zero, 8, -Math.PI / 2, 0, 0.3)), 400, 100, ambient: false);
        }
        (double X, Vector3D Light) Ball(Image image)
        {
            double Linear(int i) => image.Rgba[i] / 255.0 is var v && v <= 0.04045 ? v / 12.92 : Math.Pow((v + 0.055) / 1.055, 2.4);
            var lit = Enumerable.Range(0, 400 * 100).Where(i => image.Rgba[4 * i] > 100).ToList();
            var middle = lit[lit.Count / 2];
            return (lit.Average(i => i % 400), new(Linear(4 * middle), Linear(4 * middle + 1), Linear(4 * middle + 2)));
        }
        var (bare, seen) = (Ball(Look("opaque")), Ball(Look("clear")));
        var inside = Math.Asin(Math.Sin(tilt) / index);
        var shift = thickness * Math.Sin(tilt - inside) / Math.Cos(inside);
        var pixel = 2 * Math.Tan(0.15) / 100;
        Assert.InRange(Math.Abs(seen.X - bare.X), shift / 12 / pixel - 0.5, shift / 12 / pixel + 0.5);
        var passed = brightness * (1 - Optics.Reflectance((float)Math.Cos(tilt), 1, (float)index));
        double Left(double s) => passed * Math.Pow(s, thickness / Math.Cos(inside));
        Assert.Equal(Left(share.X), seen.Light.X, 0.005);
        Assert.Equal(Left(share.Y), seen.Light.Y, 0.005);
        Assert.Equal(Left(share.Z), seen.Light.Z, 0.005);
    }

    /// <summary>壁にぴったり付いた水を通して見た壁は、まだらにならない。</summary>
    [Fact]
    public void Wall_behind_touching_water_is_evenly_drawn()
    {
        // 向きを斜めにして、2つの面までの距離の丸め誤差が、画素ごとに違うようにする。
        var turn = QuaternionD.FromAxisAngle(new Vector3D(1, 2, 3).Normalized(), 0.3);
        var scene = With("box", more: e =>
        {
            e.Add(new SceneEdit.SetProperty(Target, TraitKeys.Shape, "size", new PropertyValue.Vector(new(3, 0.3, 3))));
            e.Add(new SceneEdit.SetPose(Target, new(turn.Rotate(new(0, 0.45, 0)), turn)));
            var water = Guid.NewGuid();
            e.Add(new SceneEdit.AddObject(water, "水", null, [TraitKeys.Shape, TraitKeys.Appearance]));
            e.Add(new SceneEdit.SetProperty(water, TraitKeys.Shape, "kind", new PropertyValue.Text("box")));
            e.Add(new SceneEdit.SetProperty(water, TraitKeys.Shape, "size", new PropertyValue.Vector(new(3, 0.7, 3))));
            e.Add(new SceneEdit.SetPose(water, new(turn.Rotate(new(0, -0.05, 0)), turn)));
            e.Add(new SceneEdit.SetProperty(water, TraitKeys.Appearance, "material", new PropertyValue.Text("clear")));
            AddLamp(e, new(0, -4, 0));
        });
        var image = Plain(scene, Camera.Of(new FreeCamera(Vector3D.Zero, 3.3, -1.3, 0.3, 0.4)), 160, 160, ambient: false);
        Assert.True(image.Rgba[4 * (80 * 160 + 80)] > 50);
        for (var y = 50; y < 110; y++)
            for (var x = 50; x < 109; x++)
                Assert.InRange(Math.Abs(image.Rgba[4 * (y * 160 + x)] - image.Rgba[4 * (y * 160 + x + 1)]), 0, 2);
    }

    /// <summary>水の表面での反射率と曲がる角度。値は教科書の式による。</summary>
    [Fact]
    public void Light_reflects_and_bends_at_a_water_surface()
    {
        Assert.Equal(0.0204, Optics.Reflectance(1, 1, 1.333f), 1e-4);
        // ブルースター角では、反射するのは片方の偏光だけになる。
        var brewster = Math.Atan(1.333);
        var ratio = Math.Pow(Math.Sin(brewster - (Math.PI / 2 - brewster)), 2);
        Assert.Equal(ratio / 2, Optics.Reflectance((float)Math.Cos(brewster), 1, 1.333f), 1e-4);
        // 水の中からは、48.6°を超えるとすべて反射する。
        Assert.True(Optics.Reflectance((float)Math.Cos(48.5 * Math.PI / 180), 1.333f, 1) < 1);
        Assert.Equal(1, Optics.Reflectance((float)Math.Cos(48.7 * Math.PI / 180), 1.333f, 1));
        var bent = Optics.Refracted(new((float)Math.Sin(1), 0, -(float)Math.Cos(1)), new(0, 0, 1), 1 / 1.333f);
        Assert.Equal(Math.Sin(1) / 1.333, bent.X, 1e-6);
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
        scene = scene with { View = scene.View with { AmbientLight = true } };
        var camera = Camera.Of(new FreeCamera(Vector3D.Zero, 8, -Math.PI / 2, 0.3, Math.PI / 4));
        var plain = Plain(scene, camera, 128, 128);
        var guided = fixture.Tracer.Render(scene, camera, 128, 128);
        bool Changed(int i) => !plain.Rgba.AsSpan(4 * i, 4).SequenceEqual(guided.Rgba.AsSpan(4 * i, 4));
        Assert.Contains(Enumerable.Range(0, 128 * 128), i => !IsObject(plain, i) && Changed(i));
        // 球の中心より上は、手前に補助線が無い。
        Assert.False(Changed((Bounds(plain).Top + 3) * 128 + 64));
    }

    [Theory]
    [InlineData(0.35)]
    [InlineData(0.05)]
    public void Guides_on_a_face_are_fully_visible_and_just_below_it_are_hidden(double elevation)
    {
        const int size = 200;
        var camera = Camera.Of(new FreeCamera(Vector3D.Zero, 2.5, -1, elevation, Math.PI / 4));
        // 直方体の上の面の高さを変える。Z 軸だけは面を貫くので、その列を除く。
        int[] Change(double? top)
        {
            var scene = top is { } z ? With("box", new(0, 0, z - 0.5)) : Scene.Create(SceneScale.Normal);
            scene = scene with { View = scene.View with { ShowGrid = true, ShowAxes = true, AmbientLight = true } };
            var plain = Plain(scene, camera, size, size);
            var guided = fixture.Tracer.Render(scene, camera, size, size);
            return [.. Enumerable.Range(0, size * size).Select(i => Math.Abs(i % size - size / 2) <= 3 ? 0 : Enumerable.Range(4 * i, 3).Max(k => Math.Abs(plain.Rgba[k] - guided.Rgba[k])))];
        }
        // 上の面の内側に写る画素。
        var face = Enumerable.Range(0, size * size).Where(i =>
        {
            var d = camera.Direction(i % size + 0.5, i / size + 0.5, size, size);
            var p = camera.Position + d * (camera.Position.Z / -d.Z);
            return d.Z < 0 && Math.Abs(p.X) < 0.45 && Math.Abs(p.Y) < 0.45;
        }).ToList();
        var (empty, onFace, below) = (Change(null), Change(0), Change(0.001));
        // 線の縁のごく薄い画素は、下地の色によって変化が丸めで消えるため、はっきり見える画素で比べる。
        Assert.Contains(face, i => empty[i] > 30);
        Assert.All(face.Where(i => empty[i] > 30), i => Assert.NotEqual(0, onFace[i]));
        Assert.All(face.Where(i => empty[i] == 0), i => Assert.Equal(0, onFace[i]));
        Assert.All(face, i => Assert.Equal(0, below[i]));
    }

    [Fact]
    public void Nearer_axis_covers_the_farther_one_when_they_overlap()
    {
        // 視点が YZ 平面の上の斜め下にあるため、手前へ伸びる −Y（薄い緑）と、奥の +Z（青）が同じ列に写る。
        var scene = Scene.Create(SceneScale.Normal);
        var camera = Camera.Of(new FreeCamera(Vector3D.Zero, 4, -Math.PI / 2, -0.5, Math.PI / 4));
        var image = fixture.Tracer.Render(scene with { View = scene.View with { ShowGrid = false, ShowAxes = true } }, camera, 129, 129);
        var pixel = 4 * (40 * 129 + 64);
        Assert.InRange(image.Rgba[pixel + 2], 100, 230);
    }

    [Fact]
    public void Torus_has_no_pinholes_at_its_outline()
    {
        var scene = With("torus");
        var image = Plain(scene, Camera.Of(new FreeCamera(Vector3D.Zero, 2.5, -1, 0.35, Math.PI / 4)), 360, 300);
        Assert.DoesNotContain(Enumerable.Range(361, 360 * 298), i => !IsObject(image, i) && IsObject(image, i - 360) && IsObject(image, i + 360));
    }

    /// <summary>止まっている画面に光線を足していくと、細かく分けて描いた画像に近づく。輪郭、補助線を含む。</summary>
    [Fact]
    public void Added_rays_approach_a_finely_sampled_image()
    {
        var scene = With("cone");
        scene = scene with { View = scene.View with { ShowAxes = true, ShowGrid = true, AmbientLight = true } };
        var camera = Camera.Of(scene);
        const int width = 160, height = 120;
        var fine = new LargeImage(scene, camera, width, height, 8);
        while (fine.Next(fixture.Tracer)) { }
        double Error(Image image) => image.Rgba.Zip(fine.Result.Rgba, (a, b) => (double)(a - b) * (a - b)).Average();
        var first = fixture.Tracer.Render(scene, camera, width, height);
        Image? last = null;
        for (var i = 1; i < RayTracer.FullSamples; i++)
            Assert.Equal(i == RayTracer.FullSamples - 1, (last = fixture.Tracer.Refine(i, i == RayTracer.FullSamples - 1, scene, camera, width, height)) is not null);
        Assert.True(Error(last!) < 0.1 * Error(first), $"{Error(last!)} と {Error(first)}");
        // 次に描き直した画像には、足した光線が残らない。
        Assert.Equal(first.Rgba, fixture.Tracer.Render(scene, camera, width, height).Rgba);
    }

    /// <summary>温度の色で描いた画素は、光の当たり方によらず、その画素に写る点の温度を表す色になる。</summary>
    [Theory]
    [InlineData("box")]
    [InlineData("sphere")]
    public void Heat_colors_match_the_temperature_at_the_point(string kind)
    {
        var turn = QuaternionD.FromAxisAngle(new Vector3D(1, 2, 3).Normalized(), 0.7);
        var pose = new Pose(new(0.1, -0.2, 0.3), turn);
        var scene = With(kind, more: e =>
        {
            e.Add(new SceneEdit.SetPose(Target, pose));
            e.Add(new SceneEdit.SetProperty(Target, TraitKeys.Shape, "radius", new PropertyValue.Real(0.5)));
            e.Add(new SceneEdit.SetProperty(Target, TraitKeys.Shape, "size", new PropertyValue.Vector(Vector3D.One)));
        });
        scene = scene with { View = scene.View with { ShowGrid = false, ShowAxes = false, ShowHeat = true } };
        // 格子の向きの取り違えも分かるように、X、Y、Z で格子の数と傾きを変える。
        var (x, y, z) = (4, 5, 6);
        var cell = new Vector3D(1.0 / x, 1.0 / y, 1.0 / z);
        double Temperature(Vector3D p) => 400 + 60 * p.X + 90 * p.Y - 40 * p.Z;
        var kelvin = Enumerable.Range(0, x * y * z).Select(i => (float)Temperature(new((i % x + 0.5) * cell.X - 0.5, (i / x % y + 0.5) * cell.Y - 0.5, (i / (x * y) + 0.5) * cell.Z - 0.5))).ToArray();
        var heat = new HeatMap(300, 500, ImmutableDictionary<Guid, TemperatureGrid>.Empty.Add(Target, new(x, y, z, new(-0.5, -0.5, -0.5), cell, kelvin)));
        var camera = Camera.Of(scene) with { Position = new(2, -1.5, 1.2) };
        var gaze = (pose.Position - camera.Position).Normalized();
        var right = Vector3D.Cross(gaze, Vector3D.UnitZ).Normalized();
        camera = camera with { Forward = gaze, Right = right, Up = Vector3D.Cross(right, gaze) };
        const int size = 128;
        var image = fixture.Tracer.Render(scene, camera, size, size, heat: heat);
        var plain = fixture.Tracer.Render(scene, camera, size, size);
        var seen = 0;
        for (var i = 0; i < size * size; i++)
        {
            if (Hit(i % size, i / size) is not { } p)
                continue;
            seen++;
            var color = HeatColors.Of((float)((Temperature(p) - 300) / 200));
            foreach (var (c, k) in new[] { (color.X, 0), (color.Y, 1), (color.Z, 2) })
                Assert.InRange(image.Rgba[4 * i + k] - 255 * c, -0.6f, 0.6f);
        }
        Assert.InRange(seen, size * size / 20, size * size);
        Assert.NotEqual(plain.Rgba, image.Rgba);
        // 録画と画像の保存は、帯に分けて描く。
        var saved = new LargeImage(scene, camera, size, size, heat: heat);
        while (saved.Next(fixture.Tracer)) { }
        Assert.Equal(image.Rgba, saved.Result.Rgba);

        // 画素の中心を通る光線が最初に当たる点。物体に固定した座標で表す。
        Vector3D? Hit(int px, int py)
        {
            var tan = Math.Tan(camera.Fov / 2);
            var ray = camera.Forward + camera.Right * (tan * (2 * (px + 0.5) / size - 1)) + camera.Up * (tan * (1 - 2 * (py + 0.5) / size));
            var inverse = pose.Inverse();
            var from = inverse.Transform(camera.Position);
            var to = inverse.Rotation.Rotate(ray.Normalized());
            if (kind == "sphere")
            {
                var b = Vector3D.Dot(from, to);
                var root = b * b - Vector3D.Dot(from, from) + 0.25;
                return root > 1e-3 ? from + to * (-b - Math.Sqrt(root)) : null;
            }
            var (near, far) = (double.NegativeInfinity, double.PositiveInfinity);
            foreach (var (o, d) in new[] { (from.X, to.X), (from.Y, to.Y), (from.Z, to.Z) })
            {
                var (s, t) = ((-0.5 - o) / d, (0.5 - o) / d);
                (near, far) = (Math.Max(near, Math.Min(s, t)), Math.Min(far, Math.Max(s, t)));
            }
            return far - near > 1e-2 ? from + to * near : null;
        }
    }
}
