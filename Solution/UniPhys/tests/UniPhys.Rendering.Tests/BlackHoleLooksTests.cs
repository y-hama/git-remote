using UniPhys.Compute;
using UniPhys.Core;

namespace UniPhys.Rendering.Tests;

/// <summary>ブラックホールの見た目の設定と、時空の形の網。</summary>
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

    /// <summary>M8 の N-15: 回らないブラックホールの網の形は、Flamm の放物面 z = √(8(r − 2)) になり、網の上の距離は、本当の距離になる。</summary>
    [Fact]
    public void Net_is_the_Flamm_paraboloid()
    {
        var table = SpaceShape.Table(0);
        for (var i = 1; i < SpaceShape.Size; i += 10)
        {
            var r = 2 + Math.Pow((double)i / (SpaceShape.Size - 1), 2) * (SpaceShape.Outer - 2);
            Assert.Equal(Math.Sqrt(8 * (r - 2)), table[i, 0] - table[0, 0], 1e-3);
            // ∫ dr / √(1 − 2/r)
            Assert.Equal(Math.Sqrt(r * (r - 2)) + 2 * Math.Log((Math.Sqrt(r) + Math.Sqrt(r - 2)) / Math.Sqrt(2)), table[i, 1], 1e-3);
            Assert.Equal(Math.Sqrt(1 - 2 / r), table[i, 3], 1e-6);
            Assert.Equal(0, table[i, 2]);
        }
    }

    /// <summary>網は、選んだ時だけ画像に重なり、帯に分けて描いても同じ画像になる。</summary>
    [Fact]
    public void Net_is_drawn_when_chosen()
    {
        const int width = 120, height = 80;
        (Scene Scene, Guid Id) With(string fabric) => Hole(("fabric", new PropertyValue.Text(fabric)), ("spin", new PropertyValue.Real(0.9)), ("glare", new PropertyValue.Real(0)));
        var bare = tracer.Render(With("none").Scene, eye, width, height).Rgba;
        var whole = tracer.Render(With("net").Scene, eye, width, height).Rgba;
        Assert.InRange(Enumerable.Range(0, width * height).Count(i => !bare.AsSpan(4 * i, 4).SequenceEqual(whole.AsSpan(4 * i, 4))), width * height / 20, width * height);
        var bands = new LargeImage(With("net").Scene, eye, width, height, bandRays: width * 30);
        while (bands.Next(tracer))
        {
        }
        Assert.Equal(whole, bands.Result.Rgba);
    }

    /// <summary>にじみのある画像を帯に分けて描いても、1枚で描いた時とほとんど同じになる。</summary>
    [Fact]
    public void Glare_has_no_seams_between_bands()
    {
        const int width = 160, height = 100;
        var (scene, id) = Hole(("glare", new PropertyValue.Real(1)));
        var surfaces = new Dictionary<Guid, Surface> { [id] = new(new([], [], 0), []) { Age = 20 } };
        var whole = tracer.Render(scene, eye, width, height, surfaces: surfaces);
        var bands = new LargeImage(scene, eye, width, height, surfaces: surfaces, bandRays: width * 30);
        while (bands.Next(tracer))
        {
        }
        var gap = whole.Rgba.Zip(bands.Result.Rgba, (a, b) => Math.Abs(a - b)).ToArray();
        Assert.InRange(gap.Average(), 0, 1);
        // 帯の境目の両側で、にじみの明るさが飛ばない。
        double Row(byte[] rgba, int y) => rgba.Skip(y * width * 4).Take(width * 4).Average(v => (double)v);
        Assert.InRange((Row(bands.Result.Rgba, 30) - Row(bands.Result.Rgba, 29)) - (Row(whole.Rgba, 30) - Row(whole.Rgba, 29)), -0.5, 0.5);
    }

    /// <summary>光のずれを 0 にすると左右の明るさが揃い、1 では近づく側（左）が明るい。円盤の模様は、時間とともに回る。</summary>
    [Fact]
    public void Shift_and_pattern_follow_the_settings()
    {
        const int width = 120, height = 80;
        (double Left, double Right) Sides(double shift)
        {
            var (scene, _) = Hole(("diskShift", new PropertyValue.Real(shift)), ("diskDetail", new PropertyValue.Real(0)), ("sky", new PropertyValue.Text("none")), ("glare", new PropertyValue.Real(0)));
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
    }
}
