using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>条件で現れる・消える・動く物と、ほかの物理の組み合わせ。</summary>
public sealed partial class SceneRuleTests
{
    private static readonly Guid Other = Guid.NewGuid(), Extra = Guid.NewGuid();

    private static SceneEdit.SetProperty Set(Guid id, string trait, string key, PropertyValue value) => new(id, trait, key, value);

    private static SceneEdit[] Solid(Guid id, string name, string kind, Vector3D at, double size, string model, params string[] traits) =>
    [
        new SceneEdit.AddObject(id, name, null, [TraitKeys.Shape, TraitKeys.Dynamics, .. traits]),
        new SceneEdit.SetPose(id, new(at, QuaternionD.Identity)),
        Set(id, TraitKeys.Shape, "kind", Text(kind)),
        Set(id, TraitKeys.Shape, "size", Vector(size, size, size)),
        Set(id, TraitKeys.Shape, "radius", Real(size / 2)),
        Set(id, TraitKeys.Dynamics, "model", Text(model)),
        Set(id, TraitKeys.Dynamics, "restitution", Real(0)),
    ];

    private static SceneEdit[] Appearing(Guid id, double after, string effect = "appear") =>
    [
        Set(id, TraitKeys.Presence, "when", Text("after")),
        Set(id, TraitKeys.Presence, "time", Real(after)),
        Set(id, TraitKeys.Presence, "effect", Text(effect)),
    ];

    private SceneWorld Run(Scene scene, double time, Action<SceneWorld>? watch = null)
    {
        var world = new SceneWorld(scene, Accelerator, _ => null, new(3, 30_000, 20_000, 4_000));
        var steps = (int)Math.Ceiling(time / world.TimeStep);
        for (var i = 0; i < steps; i++)
        {
            world.Step();
            watch?.Invoke(world);
        }
        Assert.Null(world.Halt);
        return world;
    }

    [Theory]
    [InlineData("heat")]
    [InlineData("charge")]
    [InlineData("lifetime")]
    public void ほかの特性があるシーンでも照明は距離を保ち箱は現れる(string kind)
    {
        List<SceneEdit> edits = [.. LampFleeing(), .. Solid(Box, "出る箱", "box", new(0, -3, 0.2), 0.4, "rigid", TraitKeys.Presence), .. Appearing(Box, 0.5)];
        if (kind == "heat")
            edits.AddRange([new SceneEdit.AddTrait(Walker, TraitKeys.Heat), new SceneEdit.AddTrait(Box, TraitKeys.Heat)]);
        if (kind == "charge")
            edits.AddRange([Set(Walker, TraitKeys.Dynamics, "charge", Real(1e-6)), Set(Box, TraitKeys.Dynamics, "charge", Real(1e-6))]);
        if (kind == "lifetime")
            edits.AddRange([new SceneEdit.AddTrait(Box, TraitKeys.Lifetime), Set(Box, TraitKeys.Lifetime, "appear", Real(1))]);
        var scene = Build([.. edits]);
        using var early = Run(scene, 0.25);
        Assert.False(early.Look().Bodies.ContainsKey(Box));
        // 「時間」の特性は、条件と両方が成り立つ間だけ。
        using var middle = Run(scene, 0.75);
        Assert.Equal(kind != "lifetime", middle.Look().Bodies.ContainsKey(Box));
        using var world = Run(scene, 3);
        var view = world.Look();
        Assert.True(view.Bodies.ContainsKey(Box));
        Assert.InRange(view.Poses[Box].Position.Z, 0.15, 0.25);
        var to = view.Poses[Lamp].Position - view.Poses[Walker].Position;
        Assert.InRange(Math.Sqrt(to.X * to.X + to.Y * to.Y), 1.95, 2.05);
    }

    [Fact]
    public void 気体の中に現れた物は気体を押し縮める()
    {
        var scene = Build(
            [.. Solid(Box, "出る箱", "box", new(0, -3, 0.5), 0.4, "fixed", TraitKeys.Presence), .. Appearing(Box, 0.2),
             new SceneEdit.AddObject(Extra, "気体", null, [TraitKeys.Shape, TraitKeys.Gas]),
             new SceneEdit.SetPose(Extra, new(new(0, -3, 0.5), QuaternionD.Identity)),
             Set(Extra, TraitKeys.Shape, "kind", Text("box")), Set(Extra, TraitKeys.Shape, "size", Vector(1, 1, 1))]);
        using var early = Run(scene, 0.1);
        Assert.Equal(1, early.Look().Bodies[Extra].Gas!.Value.Volume, 3);
        using var world = Run(scene, 0.4);
        Assert.Equal(1 - 0.064, world.Look().Bodies[Extra].Gas!.Value.Volume, 2e-3);
    }

    [Fact]
    public void 比熱が温度で変わる空気は表から求めた温度になる()
    {
        var scene = Build(
            [.. Solid(Box, "出る箱", "box", new(0, -3, 0.5), 0.9, "fixed", TraitKeys.Presence), .. Appearing(Box, 0.2),
             new SceneEdit.AddObject(Extra, "気体", null, [TraitKeys.Shape, TraitKeys.Gas]),
             new SceneEdit.SetPose(Extra, new(new(0, -3, 0.5), QuaternionD.Identity)),
             Set(Extra, TraitKeys.Shape, "kind", Text("box")), Set(Extra, TraitKeys.Shape, "size", Vector(1, 1, 1)), Set(Extra, TraitKeys.Gas, "medium", Text("air"))]);
        using var world = Run(scene, 0.4);
        var look = world.Look().Bodies[Extra];
        var (pressure, volume) = look.Gas!.Value;
        var law = new UniPhys.Physics.Common.GasAdiabat(new(MaterialLibrary.Entry("air", "capacity")!.Table), UniPhys.Physics.Common.GasAdiabat.Air, 293.15);
        Assert.Equal(law.Temperature(1 / volume), look.Temperature!.Value.Mean, 6);
        Assert.Equal(101325 / volume * law.Temperature(1 / volume) / 293.15, pressure, 0.5);
    }

    [Fact]
    public void 弾性体も条件で現れて落ち条件で消える()
    {
        var scene = Build(
            [.. Solid(Box, "ゴム", "sphere", new(0, -3, 0.2), 0.2, "elastic", TraitKeys.Presence), .. Appearing(Box, 0.05),
             .. Solid(Other, "消えるゴム", "sphere", new(0, 3, 0.2), 0.2, "elastic", TraitKeys.Presence), .. Appearing(Other, 0.1, "disappear")]);
        using var early = Run(scene, 0.03);
        Assert.False(early.Look().Bodies.ContainsKey(Box));
        Assert.True(early.Look().Bodies.ContainsKey(Other));
        using var world = Run(scene, 0.2);
        var view = world.Look();
        Assert.False(view.Bodies.ContainsKey(Other));
        Assert.True(view.Bodies.ContainsKey(Box));
        // 0.15 秒の自由落下は 11 cm。床に着いて止まる。
        Assert.InRange(view.Poses[Box].Position.Z, 0.08, 0.15);
    }

    [Theory]
    [InlineData(0.2)]
    [InlineData(1.0)]
    public void 弾性体も条件の位置へ動く(double height)
    {
        var scene = Build(
            [.. Solid(Box, "ゴム", "sphere", new(0, -3, height), 0.2, "elastic", TraitKeys.Motion),
             Set(Box, TraitKeys.Motion, "action", Text("point")), Set(Box, TraitKeys.Motion, "point", Vector(0.3, -3, height)),
             Set(Box, TraitKeys.Motion, "speed", Real(2))]);
        using var world = Run(scene, 0.3);
        var at = world.Look().Poses[Box].Position;
        Assert.InRange(at.X, 0.27, 0.33);
        Assert.InRange(at.Z, height - 0.03, height + 0.03);
    }

    [Fact]
    public void 流体のあるシーンでも物は現れ水も条件で現れる()
    {
        // 水の入れ物の4枚の壁。
        SceneEdit[] walls = [.. new[] { (-0.36, 0.0), (0.36, 0.0), (0.0, -0.36), (0.0, 0.36) }.SelectMany(w =>
        {
            var id = Guid.NewGuid();
            return Solid(id, "壁" + id, "box", new(w.Item1, -3 + w.Item2, 0.25), 0.1, "fixed").Append(Set(id, TraitKeys.Shape, "size", w.Item2 == 0 ? Vector(0.12, 0.84, 0.5) : Vector(0.6, 0.12, 0.5)));
        })];
        var scene = Build(
            [.. LampFleeing(), .. walls,
             .. Solid(Other, "水", "box", new(0, -3, 0.15), 0.3, "fluid", TraitKeys.Presence), .. Appearing(Other, 0.1),
             Set(Other, TraitKeys.Shape, "size", Vector(0.6, 0.6, 0.3)),
             .. Solid(Box, "出る箱", "box", new(0, -3, 0.5), 0.2, "rigid", TraitKeys.Presence), .. Appearing(Box, 0.3),
             Set(Box, TraitKeys.Dynamics, "density", Real(300))]);
        using var early = Run(scene, 0.05);
        Assert.False(early.Look().Bodies.ContainsKey(Other));
        Assert.False(early.Look().Surfaces.ContainsKey(Other));
        using var world = Run(scene, 1.5);
        var view = world.Look();
        Assert.True(view.Bodies.ContainsKey(Other));
        // 水より軽い箱は、床より上に浮かぶ。
        Assert.True(view.Poses[Box].Position.Z > 0.12, $"{view.Poses[Box].Position}");
        var to = view.Poses[Lamp].Position - view.Poses[Walker].Position;
        Assert.InRange(Math.Sqrt(to.X * to.X + to.Y * to.Y), 1.95, 2.05);
    }
}
