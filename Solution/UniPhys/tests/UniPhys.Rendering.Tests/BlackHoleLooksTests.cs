using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

/// <summary>ブラックホールの見た目の設定と、厚みのある円盤。</summary>
public sealed class BlackHoleLooksTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private readonly RayTracer tracer;

    public BlackHoleLooksTests() => tracer = new(devices.AcceleratorFor(DeviceRole.Rendering), _ => null);

    public void Dispose()
    {
        tracer.Dispose();
        devices.Dispose();
    }

    private static (Scene Scene, Guid Id) Hole(params (string Key, PropertyValue Value)[] looks)
    {
        var id = Guid.NewGuid();
        return (SceneEditor.Apply(Scene.Create(SceneScale.Macro), new SceneEdit.Batch([new SceneEdit.AddObject(id, "ブラックホール", null, [TraitKeys.BlackHole]),
            new SceneEdit.SetProperty(id, TraitKeys.BlackHole, "mass", new PropertyValue.Real(1000 / Units.GravitationalRadius)), new SceneEdit.SetProperty(id, TraitKeys.BlackHole, "disk", new PropertyValue.Text("thin")),
            .. looks.Select(p => new SceneEdit.SetProperty(id, TraitKeys.BlackHole, p.Key, p.Value))])).Scene, id);
    }

    private static readonly Camera eye = new(new(0, -45000, 5000), Vector3D.UnitX, new Vector3D(0, 5, 45).Normalized(), new Vector3D(0, 45, -5).Normalized(), 0.8, 45277);

    /// <summary>厚みのある円盤を帯に分けて描いても、同じ画像になる。</summary>
    [Fact]
    public void Thick_disk_is_the_same_in_bands()
    {
        const int width = 120, height = 80;
        var (scene, _) = Hole(("spin", new PropertyValue.Real(0.9)), ("diskPower", new PropertyValue.Real(0.2)));
        var whole = tracer.Render(scene, eye, width, height).Rgba;
        var bands = new LargeImage(scene, eye, width, height, bandRays: width * 30);
        while (bands.Next(tracer))
        {
        }
        Assert.Equal(whole, bands.Result.Rgba);
    }

    /// <summary>円盤が明るいほど、光の圧力で厚くなり、真横から見た時に広い高さを占める。</summary>
    [Fact]
    public void Brighter_disks_are_thicker()
    {
        const int width = 120, height = 80;
        var level = new Camera(new(0, -45000, 0), Vector3D.UnitX, Vector3D.UnitZ, Vector3D.UnitY, 0.8, 45000);
        int Lit(double power)
        {
            var (scene, _) = Hole(("diskPower", new PropertyValue.Real(power)), ("diskDetail", new PropertyValue.Real(0)), ("sky", new PropertyValue.Text("none")));
            var image = tracer.Render(scene, level, width, height).Rgba;
            // 中心の像を避けて、外側の列だけを数える。
            return Enumerable.Range(0, height).Count(y => image[4 * (y * width + 20)] > 40);
        }
        var (thin, thick) = (Lit(0.05), Lit(0.3));
        Assert.True(thin >= 1 && thick > 1.5 * thin, $"{thin} {thick}");
    }

    /// <summary>回転軸を視線のまわりに傾けると、画像も同じだけ傾く。</summary>
    [Fact]
    public void Tilting_the_hole_tilts_the_picture()
    {
        const int size = 100;
        var (scene, id) = Hole(("spin", new PropertyValue.Real(0.9)), ("sky", new PropertyValue.Text("none")), ("diskDetail", new PropertyValue.Real(0)));
        var level = new Camera(new(0, -45000, 0), Vector3D.UnitX, Vector3D.UnitZ, Vector3D.UnitY, 0.8, 45000);
        var upright = tracer.Render(scene, level, size, size).Rgba;
        var pose = scene.Nodes[id].Pose;
        var tilted = SceneEditor.Apply(scene, new SceneEdit.SetPose(id, pose with { Rotation = QuaternionD.FromAxisAngle(Vector3D.UnitY, Math.PI / 2) })).Scene;
        // 回転軸が z から x へ倒れる。
        var turned = tracer.Render(tilted, level, size, size).Rgba;
        double Gap(Func<int, int, int> place) => Enumerable.Range(0, size * size).Average(i => (double)Math.Abs(upright[4 * i] - turned[4 * place(i % size, i / size)]));
        var (moved, still) = (Gap((x, y) => x * size + size - 1 - y), Gap((x, y) => y * size + x));
        Assert.True(still > 3 && moved < 0.2 * still, $"{moved} {still}");
    }

    /// <summary>星空の星は、実際の星表の位置と明るさにある。最も明るいシリウスと、次のカノープスで確かめる。</summary>
    [Fact]
    public void Stars_are_the_real_ones()
    {
        const int start = 1536 * 768 * 3 + 6 * 48 * 48 + 1;
        var sky = Starlight.Table;
        var found = Enumerable.Range(0, (sky.Length - start) / 5).Select(i => sky.AsSpan(start + 5 * i, 5).ToArray()).DistinctBy(s => (s[0], s[1], s[2])).OrderByDescending(s => s[3]).ToArray();
        Assert.InRange(found.Length, 110_000, 119_000);
        // 銀河座標（銀経、銀緯）と、等級。
        foreach (var (rank, along, above, magnitude) in new[] { (0, 227.23, -8.89, -1.44), (1, 261.21, -25.29, -0.62) })
        {
            var (l, b) = (along * Math.PI / 180, above * Math.PI / 180);
            var way = new Vector3D(Math.Cos(b) * Math.Cos(l), Math.Cos(b) * Math.Sin(l), Math.Sin(b));
            Assert.InRange((new Vector3D(found[rank][0], found[rank][1], found[rank][2]) - way).Length, 0, 2e-3);
            Assert.Equal(Math.Pow(10, -0.4 * (magnitude + 1.44)), found[rank][3] / found[0][3], 0.02);
        }
    }

    /// <summary>光のずれを 0 にすると左右の明るさが揃い、1 では近づく側（左）が明るい。円盤の模様は、時間とともに回る。</summary>
    [Fact]
    public void Shift_and_pattern_follow_the_settings()
    {
        const int width = 120, height = 80;
        (double Left, double Right) Sides(double shift)
        {
            var (scene, _) = Hole(("diskShift", new PropertyValue.Real(shift)), ("diskDetail", new PropertyValue.Real(0)), ("sky", new PropertyValue.Text("none")), ("exposure", new PropertyValue.Real(0)), ("diskPower", new PropertyValue.Real(0)));
            var image = tracer.Render(scene, eye, width, height);
            double Sum(int from) => Enumerable.Range(0, width * height).Where(i => i % width / (width / 2) == from).Sum(i => (double)image.Rgba[4 * i]);
            return (Sum(0), Sum(1));
        }
        var (left, right) = Sides(0);
        Assert.InRange(left / right, 0.98, 1.02);
        (left, right) = Sides(1);
        Assert.True(left > 1.3 * right);

        var (moving, id) = Hole(("diskDetail", new PropertyValue.Real(1)));
        byte[] At(double age) => tracer.Render(moving, eye, width, height, surfaces: new Dictionary<Guid, Surface> { [id] = new(new([], [], 0), []) { Age = age } }).Rgba;
        Assert.Equal(At(10), At(10));
        Assert.NotEqual(At(10), At(15));
        // 時間の桁を落とすために巻き戻す所でも、絵が飛ばない。
        Assert.Equal(At(0), At(2 * 90 * 64));
        Assert.InRange(At(0).Zip(At(2 * 90 * 64 - 0.01), (a, b) => Math.Abs(a - b)).Average(), 0, 1);
    }
}
