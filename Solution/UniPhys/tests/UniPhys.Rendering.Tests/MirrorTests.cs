using UniPhys.Compute;
using ILGPU.Runtime;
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
    // 粗さがごく小さければ、面の光源の映り込みは鏡と同じになる。面の光る色は、強さの 25 倍。
    [InlineData("metal", 0.6, 0.02, 0.3, 0.02, "area")]
    public void Front_face_reflects_the_expected_share(string finish, double color, double lamp, double expected, double roughness = 0, string kind = "point")
    {
        var wall = Guid.NewGuid();
        var scene = Build(false,
            Box(wall, new(0, 0.25, 0), new(6, 0.5, 6), Vector3D.One * color, finish).Append(Set(wall, TraitKeys.Appearance, "roughness", roughness)),
            Lamp(Guid.NewGuid(), kind, new(0, -12, 0), 1, lamp));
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
            // 床の、鏡の手前の所を真上から見る。明るさは、階調の曲線が変えない範囲にする。
            var camera = Camera.Of(new FreeCamera(new(0, -0.5, 0), 3, -Math.PI / 2, Math.PI / 2 - 0.001, 0.15));
            var image = tracer.Render(scene, camera, 24, 24);
            for (var i = 1; i < samples; i++)
                image = tracer.Refine(i, i == samples - 1, scene, camera, 24, 24) ?? image;
            return Enumerable.Range(0, 24 * 24).Average(i => Linear(image.Rgba[4 * i]));
        }
        var mirrored = Floor(Build(true, ground, Box(wall, new(0, 0.05, 1.5), new(6, 0.1, 3), Vector3D.One, "metal"), Lamp(lamp, "area", new(0, -1, 1), 0.3, 0.04)), 64);
        var twin = Floor(Build(false, ground, Lamp(lamp, "area", new(0, -1, 1), 0.3, 0.04), Lamp(Guid.NewGuid(), "area", new(0, 1, 1), 0.3, 0.04)), 64);
        var alone = Floor(Build(false, ground, Lamp(lamp, "area", new(0, -1, 1), 0.3, 0.04)), 64);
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

    /// <summary>
    /// ざらついた金属の板を、真上の平行光で真上から見る。ハイライトの明るさは、色 × 強さ ÷ (4α²)（α は粗さの2乗）の1回の反射の分を、
    /// 細かい鏡の間で何度も反射する分 1 + 色 × (1 − E) ÷ E（E は1回で返る割合）だけ強めた値。
    /// </summary>
    [Theory]
    [InlineData(0.5, 0.2, 0.5)]
    [InlineData(0.7, 0.4, 1)]
    public void Highlight_of_a_directional_light_matches_the_formula(double roughness, double color, double intensity)
    {
        Guid floor = Guid.NewGuid(), sun = Guid.NewGuid();
        var scene = Build(false,
            Box(floor, new(0, 0, -0.5), new(6, 6, 1), Vector3D.One * color, "metal").Append(Set(floor, TraitKeys.Appearance, "roughness", roughness)),
            [new SceneEdit.AddObject(sun, "平行光", null, [TraitKeys.Light]), Set(sun, TraitKeys.Light, "kind", "directional"), Set(sun, TraitKeys.Light, "intensity", intensity)]);
        var image = tracer.Render(scene, Camera.Of(new FreeCamera(Vector3D.Zero, 8, -Math.PI / 2, Math.PI / 2 - 0.0001, 0.01)), 9, 9);
        var alpha = roughness * roughness;
        // E を、光の来る向きについての積分で求める。真上から見るので、細かい鏡の傾きは、光の向きの傾きの半分。
        const int steps = 2000;
        var once = 0.0;
        for (var i = 0; i < steps; i++)
        {
            var angle = (i + 0.5) * Math.PI / 2 / steps;
            var (cos, up) = (Math.Cos(angle / 2), Math.Cos(angle));
            var spread = alpha * alpha / (Math.PI * Math.Pow(cos * cos * (alpha * alpha - 1) + 1, 2));
            var shown = 2 * up / (up + Math.Sqrt(alpha * alpha + (1 - alpha * alpha) * up * up));
            once += spread * shown / 4 * 2 * Math.PI * Math.Sin(angle) * Math.PI / 2 / steps;
        }
        var expected = color * intensity / (4 * alpha * alpha) * (1 + color * (1 - once) / once);
        Assert.Equal(expected, Linear(image.Rgba[4 * 40]), 0.008);
    }

    /// <summary>何も吸わない粗い金属は、どの向きから見ても、どの粗さでも、受けた光をすべて返す。</summary>
    [Theory]
    [InlineData(0.3, 1)]
    [InlineData(0.6, 0.7)]
    [InlineData(1, 1)]
    [InlineData(1, 0.3)]
    public void Rough_white_metal_returns_all_light(double roughness, double cos)
    {
        using var table = devices.AcceleratorFor(DeviceRole.Rendering).Allocate1D(RayTracer.Albedo.Value);
        var shape = new ShapeData { Finish = SurfaceFinish.Metal, Color = new(1f, 1f, 1f), Rough = (float)(roughness * roughness) };
        var view = new Float3((float)Math.Sqrt(1 - cos * cos), 0f, (float)cos);
        const int across = 128;
        var sum = 0.0;
        for (var i = 0; i < across * across; i++)
            sum += RayTracer.Scattered(shape, new Float3(0f, 0f, 1f), view, (i % across + 0.5f) / across, (i / across + 0.5f) / across, table.View).Share.X;
        Assert.Equal(1, sum / (across * across), 0.03);
    }

    /// <summary>面の光源のハイライトは、光源へ飛ばす光線（粗さ 0.2 以上）と、映り込みの光線（それ未満）のどちらで求めても、同じ明るさになる。</summary>
    [Fact]
    public void Area_light_highlight_is_the_same_by_both_methods()
    {
        double Mean(double roughness)
        {
            var floor = Guid.NewGuid();
            var scene = Build(false,
                Box(floor, new(0, 0, -0.5), new(8, 8, 1), Vector3D.One * 0.8, "metal").Append(Set(floor, TraitKeys.Appearance, "roughness", roughness)),
                Lamp(Guid.NewGuid(), "area", new(0, 2, 2), 0.6, 0.03));
            var camera = Camera.Of(new FreeCamera(Vector3D.Zero, 2.8, -Math.PI / 2, Math.PI / 4, 0.7));
            var image = tracer.Render(scene, camera, 48, 48);
            for (var i = 1; i < 16; i++)
                image = tracer.Refine(i, i == 15, scene, camera, 48, 48) ?? image;
            return Enumerable.Range(0, 48 * 48).Average(i => Linear(image.Rgba[4 * i]));
        }
        var (near, wide) = (Mean(0.199), Mean(0.201));
        Assert.True(wide > 0.01, $"{wide}");
        Assert.InRange(near / wide, 0.95, 1.05);
    }

    /// <summary>画面の初めの画像の映り込みのノイズ除去は、ざらつきを減らし、光の量を変えない。</summary>
    [Fact]
    public void Denoised_reflections_are_cleaner_and_keep_the_light()
    {
        var floor = Guid.NewGuid();
        var ball = Guid.NewGuid();
        var scene = Build(false,
            Box(floor, new(0, 0, -0.5), new(8, 8, 1), Vector3D.One * 0.8, "metal").Append(Set(floor, TraitKeys.Appearance, "roughness", 0.45)),
            // 面の光源の映り込みはハイライトとして直接求めるので、均すのは、物の上の小さく明るいハイライトの映り込み。
            [new SceneEdit.AddObject(ball, "球", null, [TraitKeys.Shape, TraitKeys.Appearance]), Set(ball, TraitKeys.Shape, "kind", "sphere"), Set(ball, TraitKeys.Shape, "radius", 0.5),
                Set(ball, TraitKeys.Appearance, "finish", "metal"), Set(ball, TraitKeys.Appearance, "roughness", 0.3), new SceneEdit.SetPose(ball, new(new(0, 0.6, 0.5), QuaternionD.Identity))],
            Lamp(Guid.NewGuid(), "point", new(1, -1, 2), 0.1, 0.3));
        var camera = Camera.Of(new FreeCamera(Vector3D.Zero, 2.8, -Math.PI / 2, Math.PI / 4, 0.7));
        const int size = 96;
        double[] Values(Image image) => [.. Enumerable.Range(0, size * size).Select(i => Linear(image.Rgba[4 * i]))];
        var image = tracer.Render(scene, camera, size, size);
        for (var i = 1; i < 64; i++)
            image = tracer.Refine(i, i == 63, scene, camera, size, size) ?? image;
        var reference = Values(image);
        var raw = Values(tracer.Render(scene, camera, size, size));
        var clean = Values(tracer.Render(scene, camera, size, size, smooth: true));
        double Error(double[] values) => values.Zip(reference, (a, b) => Math.Abs(a - b)).Average();
        Assert.True(Error(clean) < Error(raw) * 0.6, $"{Error(clean)} {Error(raw)}");
        Assert.InRange(clean.Average() / reference.Average(), 0.97, 1.03);
    }

    /// <summary>画面の明るさの上限を超える光が映る粗い面は、光線を足しても暗くならない。上限は、平均した後で切る。</summary>
    [Fact]
    public void Bright_reflections_do_not_darken_when_refined()
    {
        // 明るさが上限の数倍の光る球を、ざらついた金属に映す。
        var floor = Guid.NewGuid();
        var scene = Build(false,
            Box(floor, new(0, 0, -0.5), new(8, 8, 1), Vector3D.One * 0.8, "metal").Append(Set(floor, TraitKeys.Appearance, "roughness", 0.15)),
            Lamp(Guid.NewGuid(), "area", new(0, 2, 2), 0.3, 0.02));
        var camera = Camera.Of(new FreeCamera(Vector3D.Zero, 2.8, -Math.PI / 2, Math.PI / 4, 0.7));
        const int size = 64;
        double Level(Image image) => Enumerable.Range(0, size * size).Average(i => Linear(image.Rgba[4 * i]));
        var image = tracer.Render(scene, camera, size, size);
        var first = Level(image);
        for (var i = 1; i < 16; i++)
            image = tracer.Refine(i, i == 15, scene, camera, size, size) ?? image;
        Assert.InRange(Level(image) / first, 0.95, 1.05);

        // 保存する静止画（画素を分けて描いて平均する）も同じ。
        var still = new LargeImage(scene, camera, size, size, samples: 4);
        while (still.Next(tracer)) { }
        Assert.InRange(Level(still.Result) / first, 0.95, 1.05);
    }
}
