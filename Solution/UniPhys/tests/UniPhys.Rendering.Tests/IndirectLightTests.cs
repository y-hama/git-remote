using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

/// <summary>物体に当たって跳ね返った光。明るさを、式で求まる値と、面を細かく分けて足した値で確かめる。</summary>
public class IndirectLightTests(AreaLightFixture fixture) : IClassFixture<AreaLightFixture>
{
    private static readonly Guid Lamp = Guid.NewGuid(), Room = Guid.NewGuid(), Floor = Guid.NewGuid(), Wall = Guid.NewGuid();

    private static SceneEdit Set(Guid id, string trait, string key, PropertyValue value) => new SceneEdit.SetProperty(id, trait, key, value);

    private static SceneEdit[] Body(Guid id, string kind, string key, PropertyValue size, Vector3D color, Vector3D at) =>
    [
        new SceneEdit.AddObject(id, kind, null, [TraitKeys.Shape, TraitKeys.Appearance]), Set(id, TraitKeys.Shape, "kind", new PropertyValue.Text(kind)), Set(id, TraitKeys.Shape, key, size),
        Set(id, TraitKeys.Appearance, "color", new PropertyValue.Vector(color)), new SceneEdit.SetPose(id, new(at, QuaternionD.Identity)),
    ];

    private static SceneEdit[] Light(string kind, double intensity, Pose pose) =>
        [new SceneEdit.AddObject(Lamp, "光", null, [TraitKeys.Light]), Set(Lamp, TraitKeys.Light, "kind", new PropertyValue.Text(kind)), Set(Lamp, TraitKeys.Light, "intensity", new PropertyValue.Real(intensity)), new SceneEdit.SetPose(Lamp, pose)];

    private static Scene Of(bool indirect, params SceneEdit[] edits)
    {
        var scene = SceneEditor.Apply(Scene.Create(SceneScale.Normal), new SceneEdit.Batch([.. edits])).Scene;
        return scene with { View = scene.View with { ShowGrid = false, ShowAxes = false, AmbientLight = false, IndirectLight = indirect } };
    }

    private static double Linear(byte value) => value / 255.0 is var v && v <= 0.04045 ? v / 12.92 : Math.Pow((v + 0.055) / 1.055, 2.4);

    /// <summary>samples 枚を重ねた画像の、光の量の平均。</summary>
    private Vector3D Mean(Scene scene, Camera camera, int samples, int size = 32)
    {
        var image = fixture.Tracer.Render(scene, camera, size, size);
        for (var i = 1; i < samples; i++)
            image = fixture.Tracer.Refine(i, i == samples - 1, scene, camera, size, size) ?? image;
        double Channel(int c) => Enumerable.Range(0, size * size).Average(i => Linear(image.Rgba[4 * i + c]));
        return new(Channel(0), Channel(1), Channel(2));
    }

    [Fact]
    public void Light_inside_a_closed_sphere_adds_up_to_the_sum_of_all_bounces()
    {
        // 中心の光源は、壁を一様に E で照らす。反射率 c の閉じた球の中では、見える光は cE + c²E + c³E + … = cE / (1 − c) になる。
        const double radius = 2, reach = 5;
        var c = new Vector3D(0.7, 0.5, 0.3);
        const double direct = 0.3;
        SceneEdit[] parts = [.. Body(Room, "sphere", "radius", new PropertyValue.Real(radius), c, default), .. Light("point", direct * radius * radius / (reach * reach), Pose.Identity)];
        var camera = Camera.Of(new FreeCamera(new(0.4, 0.3, 0.2), 0.5, 0.4, 0.3, 0.1));
        var (without, with) = (Mean(Of(false, parts), camera, 1), Mean(Of(true, parts), camera, 32));
        foreach (var (albedo, plain, full) in new[] { (c.X, without.X, with.X), (c.Y, without.Y, with.Y), (c.Z, without.Z, with.Z) })
        {
            Assert.Equal(1, plain / (albedo * direct), 0.02);
            Assert.Equal(1, full / (albedo * direct / (1 - albedo)), 0.02);
        }
    }

    [Fact]
    public void A_red_wall_lights_the_floor_red()
    {
        // 平行光は、壁に正面から当たり、床には当たらない。床は、壁で跳ね返った光だけで見える。
        var white = new Vector3D(1, 1, 1);
        SceneEdit[] parts =
        [
            .. Body(Floor, "box", "size", new PropertyValue.Vector(new(8, 8, 1)), white, new(0, 0, -0.5)),
            .. Body(Wall, "box", "size", new PropertyValue.Vector(new(1, 2, 2)), new(0.9, 0, 0), new(-0.5, 0, 1)),
            .. Light("directional", 1, new(default, QuaternionD.FromAxisAngle(Vector3D.UnitY, Math.PI / 2))),
        ];
        var at = new Vector3D(1, 0, 0);
        var camera = Camera.Of(new FreeCamera(at, 0.05, 0.3, 1.2, 0.05));
        Assert.Equal(0, Mean(Of(false, parts), camera, 1).Length, 1e-6);
        var seen = Mean(Of(true, parts), camera, 32);

        // 明るさ 0.9 の壁の、細かく分けた面から届く光の和。床から壁へ戻って跳ね返る分は、壁の色が濃く床が見えるので、下で加える。
        const int cells = 200;
        double FromWall(Vector3D p) => Enumerable.Range(0, cells * cells).Sum(i =>
        {
            var to = new Vector3D(0, (i % cells + 0.5) * 2 / cells - 1, (i / cells + 0.5) * 2 / cells) - p;
            return to.Z * p.X / Math.Pow(to.Length, 4) * (4.0 / (cells * cells)) / Math.PI;
        });
        var once = 0.9 * FromWall(at);
        Assert.InRange(seen.X, once * 0.99, once * 1.12);
        Assert.Equal(0, seen.Y, 1e-6);
        Assert.Equal(0, seen.Z, 1e-6);
    }

    [Fact]
    public void Grain_fades_as_samples_are_added()
    {
        // 何度も跳ね返る光が、画素ごとに正しい値へ近づくこと。跳ね返る向きどうしが連動すると、いくら足してもざらつきが残る。
        var scene = Chamber();
        var camera = Camera.Of(new FreeCamera(new(0, 1, 1), 0.05, -1.3, 0.1, 0.05));
        const int size = 32, samples = 64;
        var image = fixture.Tracer.Render(scene, camera, size, size);
        for (var i = 1; i < samples; i++)
            image = fixture.Tracer.Refine(i, i == samples - 1, scene, camera, size, size) ?? image;
        var values = Enumerable.Range(0, size * size).Select(i => Linear(image.Rgba[4 * i + 1])).ToArray();
        var mean = values.Average();
        var grain = Math.Sqrt(values.Average(v => (v - mean) * (v - mean))) / mean;
        Assert.True(grain < 0.05, $"ざらつき {grain:P1}");
    }

    [Fact]
    public void Light_does_not_leak_through_a_ball_resting_on_the_floor()
    {
        // 球が床に触れる所では、光線の始まりが球の中に入ることがある。球の中へは、外の光は届かない。
        SceneEdit[] ball = [.. Body(Wall, "sphere", "radius", new PropertyValue.Real(0.3), new(0.8, 0.8, 0.8), new(0, 0, 0.3))];
        var scene = Chamber(ball);
        // 画素が粗いほど、面から離して光線を始めるので、漏れやすい。
        var camera = Camera.Of(new FreeCamera(new(0, -0.04, 0), 4, -Math.PI / 2, 0.2, 0.3));
        const int size = 32, samples = 16;
        var image = fixture.Tracer.Render(scene, camera, size, size);
        for (var i = 1; i < samples; i++)
            image = fixture.Tracer.Refine(i, i == samples - 1, scene, camera, size, size) ?? image;
        var middle = Linear(image.Rgba[4 * (size / 2 * size + size / 2) + 1]);
        // 画素を縦横10倍に細かくして求めた値は 0.088。光が漏れると 0.11 になる。
        Assert.True(middle < 0.09, $"明るさ {middle}");
    }

    /// <summary>天井の照明が照らす、奥行きと高さが2の部屋。手前は開いている。</summary>
    private static Scene Chamber(params SceneEdit[] more)
    {
        var gray = new Vector3D(0.8, 0.8, 0.8);
        SceneEdit[] Slab(Vector3D size, Vector3D at) => Body(Guid.NewGuid(), "box", "size", new PropertyValue.Vector(size), gray, at);
        return Of(true, [.. Slab(new(2.2, 2.2, 0.1), new(0, 0, -0.05)), .. Slab(new(2.2, 2.2, 0.1), new(0, 0, 2.05)), .. Slab(new(2.2, 0.1, 2), new(0, 1.05, 1)), .. Slab(new(0.1, 2.2, 2), new(-1.05, 0, 1)), .. Slab(new(0.1, 2.2, 2), new(1.05, 0, 1)),
            .. Body(Lamp, "box", "size", new PropertyValue.Vector(new(0.6, 0.6, 0.004)), gray, new(0, 0, 2)), new SceneEdit.AddTrait(Lamp, TraitKeys.Light), Set(Lamp, TraitKeys.Light, "kind", new PropertyValue.Text("area")), Set(Lamp, TraitKeys.Light, "intensity", new PropertyValue.Real(0.03)), .. more]);
    }
}
