using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

public sealed class AreaLightFixture : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public AreaLightFixture()
    {
        var meshes = new Dictionary<string, MeshBvh> { ["cube.obj"] = new(RayTracerFixture.Cube), ["ball.obj"] = new(AreaLightTests.Ball(24)) };
        Tracer = new(devices.AcceleratorFor(DeviceRole.Rendering), meshes.GetValueOrDefault);
    }

    public RayTracer Tracer { get; }

    public void Dispose()
    {
        Tracer.Dispose();
        devices.Dispose();
    }
}

/// <summary>物体の形のまま光る光源。明るさと影を、理論と、面を細かく分けて足した値で確かめる。</summary>
public class AreaLightTests(AreaLightFixture fixture) : IClassFixture<AreaLightFixture>
{
    private static readonly Guid Lamp = Guid.NewGuid(), Floor = Guid.NewGuid(), Wall = Guid.NewGuid();
    private readonly RayTracer tracer = fixture.Tracer;

    /// <summary>半径 0.5 の球を、緯度と経度に分けた三角形で表したもの。</summary>
    internal static Mesh Ball(int rows)
    {
        Vector3D At(int i, int j) => new Vector3D(Math.Sin(Math.PI * i / rows) * Math.Cos(Math.PI * j / rows), Math.Sin(Math.PI * i / rows) * Math.Sin(Math.PI * j / rows), Math.Cos(Math.PI * i / rows)) * 0.5;
        var points = Enumerable.Range(0, rows + 1).SelectMany(i => Enumerable.Range(0, 2 * rows).Select(j => At(i, j))).ToList();
        int Index(int i, int j) => i * 2 * rows + j % (2 * rows);
        return new([.. points], [.. Enumerable.Range(0, rows).SelectMany(i => Enumerable.Range(0, 2 * rows).SelectMany(j => new[]
            { (Index(i, j), Index(i + 1, j), Index(i + 1, j + 1)), (Index(i, j), Index(i + 1, j + 1), Index(i, j + 1)) }.Where((_, k) => k == 0 ? i < rows - 1 : i > 0)))]);
    }

    private static SceneEdit Set(Guid id, string trait, string key, double value) => new SceneEdit.SetProperty(id, trait, key, new PropertyValue.Real(value));
    private static SceneEdit Set(Guid id, string trait, string key, string value) => new SceneEdit.SetProperty(id, trait, key, new PropertyValue.Text(value));
    private static SceneEdit Set(Guid id, string trait, string key, Vector3D value) => new SceneEdit.SetProperty(id, trait, key, new PropertyValue.Vector(value));

    /// <summary>上面が z = 0 の白い床と、その上の光る物体。</summary>
    private static Scene Lit(string shape, Pose pose, Vector3D scale, double intensity, params SceneEdit[] more)
    {
        var mesh = shape.EndsWith(".obj", StringComparison.Ordinal);
        return SceneEditor.Apply(Scene.Create(SceneScale.Normal), new SceneEdit.Batch([
            new SceneEdit.AddObject(Floor, "床", null, [TraitKeys.Shape, TraitKeys.Appearance]), Set(Floor, TraitKeys.Shape, "kind", "box"), Set(Floor, TraitKeys.Shape, "size", new Vector3D(40, 40, 1)),
            Set(Floor, TraitKeys.Appearance, "color", Vector3D.One), new SceneEdit.SetPose(Floor, new(new(0, 0, -0.5), QuaternionD.Identity)),
            new SceneEdit.AddObject(Lamp, "光", null, [TraitKeys.Shape, TraitKeys.Light]), Set(Lamp, TraitKeys.Shape, "kind", mesh ? "mesh" : shape), Set(Lamp, TraitKeys.Shape, "file", mesh ? shape : ""),
            Set(Lamp, TraitKeys.Light, "kind", "area"), Set(Lamp, TraitKeys.Light, "intensity", intensity), new SceneEdit.SetPose(Lamp, pose), new SceneEdit.SetScale(Lamp, scale), .. more])).Scene;
    }

    private static double Linear(byte value) => value / 255.0 is var v && v <= 0.04045 ? v / 12.92 : Math.Pow((v + 0.055) / 1.055, 2.4);

    /// <summary>床の点 at のまわりを真上近くから見た、明るさの平均とばらつき。</summary>
    private (double Mean, double Spread) Brightness(Scene scene, Vector3D at, double height = 0.02, int size = 48)
    {
        var camera = Camera.Of(new FreeCamera(at, height, 0.3, 1.2, 0.02));
        var image = tracer.Render(scene with { View = scene.View with { ShowGrid = false, ShowAxes = false, AmbientLight = false } }, camera, size, size);
        var values = Enumerable.Range(0, size * size).Select(i => Linear(image.Rgba[4 * i])).ToArray();
        var mean = values.Average();
        return (mean, Math.Sqrt(values.Average(v => (v - mean) * (v - mean))));
    }

    /// <summary>面を細かく分けて足した、床の点 at の明るさ。凸の物体だけ。</summary>
    private static double Sum(IEnumerable<(Vector3D At, Vector3D Area)> parts, Pose pose, double intensity, Vector3D at)
    {
        var (light, area) = (0.0, 0.0);
        foreach (var (p, a) in parts)
        {
            var (to, n) = (pose.Transform(p) - at, pose.Rotation.Rotate(a));
            area += a.Length;
            light += Math.Max(0, to.Z) * Math.Max(0, -Vector3D.Dot(n, to)) / Math.Pow(to.Length, 4);
        }
        return light * 4 * 25 / area * intensity;
    }

    private static IEnumerable<(Vector3D, Vector3D)> Grid(int n, int m, Func<double, double, Vector3D> at)
    {
        for (var i = 0; i < n; i++)
            for (var j = 0; j < m; j++)
            {
                double u = (i + 0.5) / n, v = (j + 0.5) / m, h = 1e-5;
                yield return (at(u, v), Vector3D.Cross(at(u + h, v) - at(u - h, v), at(u, v + h) - at(u, v - h)) * (1 / (4 * h * h * n * m)));
            }
    }

    /// <summary>既定の大きさの形を scale 倍した表面。面の向きは外側。</summary>
    private static IEnumerable<(Vector3D, Vector3D)> Parts(string shape, Vector3D scale)
    {
        const int n = 300;
        Vector3D S(double x, double y, double z) => new(x * scale.X, y * scale.Y, z * scale.Z);
        (double C, double S) Turn(double u) => (Math.Cos(2 * Math.PI * u), Math.Sin(2 * Math.PI * u));
        Vector3D Disc(double u, double v, double z) => S(0.5 * v * Turn(u).C, 0.5 * v * Turn(u).S, z);
        return shape switch
        {
            "sphere" or "ball.obj" => Grid(n, n, (u, v) => S(0.5 * Math.Sin(Math.PI * v) * Turn(-u).C, 0.5 * Math.Sin(Math.PI * v) * Turn(-u).S, 0.5 * Math.Cos(Math.PI * v))),
            "cylinder" => [.. Grid(n, n, (u, v) => S(0.5 * Turn(u).C, 0.5 * Turn(u).S, v - 0.5)), .. Grid(n, n, (u, v) => Disc(-u, v, 0.5)), .. Grid(n, n, (u, v) => Disc(u, v, -0.5))],
            "cone" => [.. Grid(n, n, (u, v) => S(0.5 * (1 - v) * Turn(u).C, 0.5 * (1 - v) * Turn(u).S, v - 0.5)), .. Grid(n, n, (u, v) => Disc(u, v, -0.5))],
            _ => [.. Enumerable.Range(0, 3).SelectMany(axis => new[] { -0.5, 0.5 }.SelectMany(side => Grid(n, n, (u, v) =>
                {
                    var (a, b) = side > 0 ? (u - 0.5, v - 0.5) : (v - 0.5, u - 0.5);
                    return axis == 0 ? S(side, a, b) : axis == 1 ? S(b, side, a) : S(a, b, side);
                })))],
        };
    }

    [Theory]
    [InlineData("sphere")]
    [InlineData("box")]
    [InlineData("cylinder")]
    [InlineData("cone")]
    [InlineData("cube.obj")]
    [InlineData("ball.obj")]
    public void Floor_is_as_bright_as_the_integral_over_the_shining_surface(string shape)
    {
        var turn = QuaternionD.FromAxisAngle(new Vector3D(1, 2, 0.5).Normalized(), 0.7);
        foreach (var (scale, height, at) in new (Vector3D, double, Vector3D)[]
        {
            (Vector3D.One, 2, new(0.4, 0.3, 0)),              // ふつうの距離
            (new(1.6, 0.6, 0.25), 1.2, new(-0.5, 0.2, 0)),    // 平たく伸ばした形
            (Vector3D.One, 0.95, new(0.1, 0, 0)),             // 床のすぐ上
            (Vector3D.One, 6, new(5, -6, 0)),                 // 遠く
        })
        {
            var pose = new Pose(new(0, 0, height), turn);
            var theory = Sum(Parts(shape, scale), pose, 1, at);
            var intensity = 0.4 / theory;
            var (mean, spread) = Brightness(Lit(shape, pose, scale, intensity), at);
            Assert.True(Math.Abs(mean / 0.4 - 1) < 0.015, $"{shape} {height}: {mean / 0.4:F4}");
            Assert.True(spread / 0.4 < 0.25, $"{shape} {height}: ばらつき {spread / 0.4:F3}");
        }
    }

    /// <summary>球の光源は、面のどこからも球の全体が見えれば、中心に置いた点の光源と同じ明るさになる（理論どおり）。</summary>
    [Fact]
    public void Ball_lights_the_floor_exactly_like_a_point_of_the_same_intensity()
    {
        var pose = new Pose(new(0, 0, 3), QuaternionD.Identity);
        foreach (var x in new[] { 0.0, 2, 5 })
        {
            var intensity = 0.4 / (25 * 3 / Math.Pow(9 + x * x, 1.5));
            Assert.Equal(0.4, Brightness(Lit("sphere", pose, Vector3D.One, intensity), new(x, 0, 0)).Mean, 0.4 * 0.005);
        }
    }

    /// <summary>トーラスは、自分の手前の部分に隠れる所を除いて光る。遠くから見た光を、見える形の面積から求めた値と比べる。</summary>
    [Fact]
    public void Torus_hides_its_own_far_side()
    {
        // 横（管の輪の面の中）から見る。手前の管が、奥の管を隠す。
        const double major = 0.5, minor = 0.2, far = 100;
        var pose = new Pose(new(0, 0, far), QuaternionD.FromAxisAngle(Vector3D.UnitX, Math.PI / 2));
        // 真横から見た影絵は、長さ 2R の帯と、両端の半円。
        var silhouette = 2 * major * 2 * minor + Math.PI * minor * minor;
        var expected = 4 * 25 / (4 * Math.PI * Math.PI * major * minor) * silhouette / (far * far);
        var (mean, _) = Brightness(Lit("torus", pose, Vector3D.One, 0.4 / expected), Vector3D.Zero);
        Assert.Equal(0.4, mean, 0.4 * 0.02);
    }

    /// <summary>寝かせた細い輪の近く。輪の太さの内側の隠れ方は、細いので無視できる（管の向こう側の点は、向きで除く）。</summary>
    [Theory]
    [InlineData(0.15, 0.4)]
    [InlineData(1.0, 0.8)]
    public void Thin_ring_lights_the_floor_as_the_integral_over_it(double height, double x)
    {
        const double major = 0.5, minor = 0.02;
        var pose = new Pose(new(0, 0, height), QuaternionD.Identity);
        var at = new Vector3D(x, 0, 0);
        var parts = Grid(2000, 200, (u, v) => new((major + minor * Math.Cos(2 * Math.PI * v)) * Math.Cos(2 * Math.PI * u), (major + minor * Math.Cos(2 * Math.PI * v)) * Math.Sin(2 * Math.PI * u), minor * Math.Sin(2 * Math.PI * v)));
        var (mean, spread) = Brightness(Lit("torus", pose, Vector3D.One, 0.4 / Sum(parts, pose, 1, at), Set(Lamp, TraitKeys.Shape, "minorRadius", minor)), at);
        Assert.Equal(0.4, mean, 0.4 * 0.015);
        Assert.InRange(spread / 0.4, 0, 0.2);
    }

    /// <summary>影の縁は、光る球のうち見えている部分の割合のとおりに、なだらかに暗くなる。</summary>
    [Fact]
    public void Shadow_edge_blurs_as_the_visible_part_of_the_light()
    {
        // 高さ 6 の半径 0.5 の球と、高さ 2 で x < 0 をふさぐ薄い板。
        var scene = Lit("sphere", new(new(0, 0, 6), QuaternionD.Identity), Vector3D.One, 0.8,
            new SceneEdit.AddObject(Wall, "板", null, [TraitKeys.Shape]), Set(Wall, TraitKeys.Shape, "kind", "box"), Set(Wall, TraitKeys.Shape, "size", new Vector3D(10, 10, 0.001)), new SceneEdit.SetPose(Wall, new(new(-5, 0, 2), QuaternionD.Identity)));
        var open = 0.8 * 25 / 36;
        foreach (var x in new[] { -0.35, -0.2, -0.1, 0, 0.1, 0.2, 0.35 })
        {
            // 床の点から板の縁を通る直線は、球の高さで中心から 3x だけ離れた所を通る（球は遠いので、円とみなせる）。
            var cut = Math.Clamp(-2 * x / 0.5, -1, 1);
            var seen = (Math.Acos(cut) - cut * Math.Sqrt(1 - cut * cut)) / Math.PI;
            Assert.Equal(open * seen, Brightness(scene, new(x, 0, 0), size: 64).Mean, open * 0.02);
        }
    }

    [Fact]
    public void Shining_surface_shows_its_color()
    {
        var scene = Lit("box", new(new(0, 0, 2), QuaternionD.Identity), Vector3D.One, 1, Set(Lamp, TraitKeys.Light, "color", new Vector3D(1, 0.5, 0.25)));
        scene = scene with { View = scene.View with { ShowGrid = false, ShowAxes = false, AmbientLight = false } };
        var image = tracer.Render(scene, Camera.Of(new FreeCamera(new(0, 0, 2), 4, 0.4, 0.3, 0.8)), 33, 33);
        var middle = 4 * (16 * 33 + 16);
        Assert.Equal((255, 188, 137), (image.Rgba[middle], image.Rgba[middle + 1], image.Rgba[middle + 2]));
        // 同じ入力なら、同じ画像になる。
        Assert.Equal(image.Rgba, tracer.Render(scene, Camera.Of(new FreeCamera(new(0, 0, 2), 4, 0.4, 0.3, 0.8)), 33, 33).Rgba);
    }

    /// <summary>光速に近い物体のための計算でも、遅ければ、止まった物と同じ明るさになる。</summary>
    [Fact]
    public void Slow_motion_does_not_change_the_brightness()
    {
        var pose = new Pose(new(0, 0, 3), QuaternionD.Identity);
        var still = Lit("cylinder", pose, Vector3D.One, 0.3);
        // 光速の 0.01% で動く板。
        var moving = SceneEditor.Apply(still, new SceneEdit.Batch([new SceneEdit.AddTrait(Floor, TraitKeys.Dynamics), Set(Floor, TraitKeys.Dynamics, "velocity", new Vector3D(3e4, 0, 0))])).Scene;
        var expected = Brightness(still, new(1, 0, 0)).Mean;
        Assert.Equal(expected, Brightness(moving, new(1, 0, 0)).Mean, expected * 0.02);
    }

    [Fact]
    public void Area_kind_needs_a_shape()
    {
        var scene = Lit("sphere", Pose.Identity, Vector3D.One, 1);
        Assert.Throws<SceneEditException>(() => SceneEditor.Apply(scene, new SceneEdit.RemoveTrait(Lamp, TraitKeys.Shape)));
        var bare = SceneEditor.Apply(scene, new SceneEdit.Batch([Set(Lamp, TraitKeys.Light, "kind", "point"), new SceneEdit.RemoveTrait(Lamp, TraitKeys.Shape)])).Scene;
        Assert.Throws<SceneEditException>(() => SceneEditor.Apply(bare, Set(Lamp, TraitKeys.Light, "kind", "area")));
    }
}
