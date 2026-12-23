using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>膨張する宇宙。合格とする差は docs/plan/M8.md の N-11。</summary>
public sealed class UniverseTests : IDisposable
{
    private const double year = 31_557_600;
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private ILGPU.Runtime.Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    private static Scene Make(double matter = 0.31, double dark = 0.69, double lumps = 0.81, double count = 1500, double redshift = 9, double radius = 2.5e8)
    {
        var id = new Guid(1, 0, 0, new byte[8]);
        SceneEdit Set(string key, double value) => new SceneEdit.SetProperty(id, TraitKeys.Universe, key, new PropertyValue.Real(value));
        return SceneEditor.Apply(Scene.Create(SceneScale.Macro), new SceneEdit.Batch([new SceneEdit.AddObject(id, "宇宙", null, [TraitKeys.Universe]), Set("matter", matter), Set("darkEnergy", dark), Set("lumps", lumps), Set("count", count), Set("redshift", redshift), Set("radius", radius * StarField.LightYear)])).Scene;
    }

    /// <summary>厳密解のある宇宙。物質だけなら a ∝ t^(2/3)、物質と暗黒エネルギーなら sinh の式。</summary>
    [Fact]
    public void Expansion_matches_the_exact_solutions()
    {
        const double hubble = 67.7e3 / Cosmology.Megaparsec;
        var flat = new Cosmology(hubble, 1, 0);
        Assert.Equal(2 / (3 * hubble), flat.Age(1), 1e-9 / hubble);
        Assert.Equal(Math.Pow(0.3, 2.0 / 3), flat.Scale(0.2 / hubble), 9);
        Assert.Equal(0.25, flat.Growth(0.25), 1e-6);
        Assert.Equal(1, flat.GrowthRate(0.5), 1e-6);
        Assert.Equal(2 * 299_792_458 / hubble * (1 - Math.Sqrt(0.25)), flat.Distance(0.25), 1e-6 / hubble * 299_792_458);
        var ours = new Cosmology(hubble, 0.31, 0.69);
        double Exact(double t) => Math.Pow(0.31 / 0.69, 1.0 / 3) * Math.Pow(Math.Sinh(1.5 * Math.Sqrt(0.69) * hubble * t), 2.0 / 3);
        foreach (var t in new[] { 0.02, 0.3, 0.95, 2.5 })
            Assert.Equal(1, ours.Scale(t / hubble) / Exact(t / hubble), 1e-7);
        Assert.Equal(13.8, ours.Age(1) / year / 1e9, 0.05);
    }

    /// <summary>膨張を式で与えなくても、点の球は Friedmann 方程式のとおりに広がる。</summary>
    [Theory]
    [InlineData(0.31, 0.69)]
    [InlineData(1, 0)]
    [InlineData(0.3, 0)]
    public void Uniform_sphere_expands_as_the_universe_does(double matter, double dark)
    {
        using var world = new UniverseWorld(Make(matter, dark, 0), Accelerator);
        while (world.Look().Bodies.Values.Single().Universe!.Scale < 1)
            for (var i = 0; i < 20; i++)
                world.Step();
        var look = world.Look();
        Assert.InRange(Math.Abs(look.Bodies.Values.Single().Universe!.Difference), 0, 1e-3);
    }

    /// <summary>小さなむらは、線形の理論の割合で育つ。</summary>
    [Fact]
    public void Small_lumps_grow_as_the_linear_theory_says()
    {
        var scene = Make(lumps: 0.05, count: 10_000);
        var field = UniverseField.Of(((SceneObject)scene.Nodes.Values.Single()).Trait(TraitKeys.Universe)!);
        using var world = new UniverseWorld(scene, Accelerator);
        double a;
        while ((a = world.Look().Bodies.Values.Single().Universe!.Scale) < 0.7)
            for (var i = 0; i < 10; i++)
                world.Step();
        var now = world.Look().Surfaces.Values.Single().Vertices;
        // 球の半径の半分くらいの長さの波ごとに比べる。球と同じくらい長い波は、外の物質にも引かれるので、球だけでは正しく育たない。
        var (along, size) = (0.0, 0.0);
        for (var n = 0; n < 60; n++)
        {
            var (z, angle) = (1 - (2 * n + 1) / 60.0, n * 2.399963);
            var k = new Vector3D(Math.Sqrt(1 - z * z) * Math.Cos(angle), Math.Sqrt(1 - z * z) * Math.Sin(angle), z) * (2 * Math.PI / (0.55 * field.Radius));
            Vector3D first = default, later = default;
            for (var i = 0; i < now.Length; i++)
            {
                var q = field.Places[i];
                var weight = Math.Pow(1 - Vector3D.Dot(q, q) / (field.Radius * field.Radius * 1.05), 2);
                var (s, c) = Math.SinCos(Vector3D.Dot(k, q));
                first += new Vector3D(s, c, 0) * (weight * Vector3D.Dot(k, field.Moves[i]));
                later += new Vector3D(s, c, 0) * (weight * Vector3D.Dot(k, now[i] - q));
            }
            (along, size) = (along + Vector3D.Dot(first, later), size + Vector3D.Dot(first, first));
        }
        Assert.Equal(1, along / size / field.Space.Growth(a), 0.05);
    }

    /// <summary>付けたむらの強さは、特性で決めた σ8 に合う。</summary>
    [Fact]
    public void Lumps_have_the_given_strength()
    {
        var field = UniverseField.Of(((SceneObject)Make(count: 30_000).Nodes.Values.Single()).Trait(TraitKeys.Universe)!);
        // ずれの発散から、半径 8 Mpc/h の球の中の平均の密度を求める。球の表面を通って出た量に等しい。
        var ball = 8 / 0.677 * Cosmology.Megaparsec;
        var dice = new Random(5);
        var (sum, count) = (0.0, 0);
        for (var k = 0; k < 400; k++)
        {
            var center = new Vector3D(dice.NextDouble() - 0.5, dice.NextDouble() - 0.5, dice.NextDouble() - 0.5) * (1.1 * field.Radius);
            if (center.Length + 1.3 * ball > field.Radius)
                continue;
            // 今まで同じ割合で育ったとした位置の数を、むらの無い時と比べる。小さなむらにするため 1/20 にする。
            double inside = 0;
            for (var i = 0; i < field.Places.Length; i++)
            {
                var r = field.Places[i] - center;
                // 境目をなだらかにした球で数える。
                double Share(double d) => 1 / (1 + Math.Exp((d - ball) / (0.08 * ball)));
                inside += Share((r + field.Moves[i] * 0.05).Length) - Share(r.Length);
            }
            var delta = inside * 20 / (4 * Math.PI / 3 * Math.Pow(ball / field.Spacing, 3));
            (sum, count) = (sum + delta * delta, count + 1);
        }
        Assert.InRange(Math.Sqrt(sum / count), 0.55, 1.05);
    }

    [Fact]
    public void Matter_gathers_into_clumps_by_the_present_day()
    {
        using var world = new UniverseWorld(Make(radius: 1e8), Accelerator);
        double Closest() => world.Look().Surfaces.Values.Single().Vertices is var p ? p.Where((_, i) => i % 7 == 0).Average(x => p.Where(y => y != x).Min(y => (y - x).Length)) : 0;
        var before = Closest();
        while (world.Look().Bodies.Values.Single().Universe!.Scale < 1)
            for (var i = 0; i < 20; i++)
                world.Step();
        Assert.InRange(Closest() / before, 0.005, 0.7);
        Assert.InRange(world.Look().Total.MomentumError, 0, 1e-4);
    }

    [Fact]
    public void Impossible_or_mixed_scenes_are_refused()
    {
        Assert.Throws<WorldException>(() => new UniverseWorld(Make(0.05, 2, redshift: 20), Accelerator));
        var mixed = SceneEditor.Apply(Make(), new SceneEdit.AddObject(Guid.NewGuid(), "星", null, [TraitKeys.Stars])).Scene;
        Assert.Throws<WorldException>(() => new UniverseWorld(mixed, Accelerator));
    }
}
