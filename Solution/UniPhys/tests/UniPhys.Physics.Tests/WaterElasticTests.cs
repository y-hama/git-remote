using UniPhys.Core;

namespace UniPhys.Physics.Tests;

/// <summary>水と弾性体の連成。浮力、付加質量の理論値と比べる。</summary>
public sealed partial class SceneRuleTests
{
    /// <summary>容器の無い、底が床の大きな水槽の代わりの水。端は動かない壁とみなされる。</summary>
    private static Scene Pool(double density, string model, Vector3D at, double size = 0.1, string kind = "box", double depth = 0.3)
    {
        var scene = Scene.Create() with { Gravity = new(0, 0, -9.81) };
        SceneEdit[] edits =
        [
            .. Solid(Box, "物", kind, at, size, model), Set(Box, TraitKeys.Dynamics, "density", Real(density)),
            .. Solid(Other, "水", "box", new(0, -3, depth / 2), 0.3, "fluid"), Set(Other, TraitKeys.Shape, "size", Vector(0.4, 0.4, depth)),
        ];
        foreach (var edit in edits)
            scene = SceneEditor.Apply(scene, edit).Scene;
        return scene;
    }

    [Theory]
    [InlineData("rigid")]
    [InlineData("elastic")]
    public void 水と同じ密度の物は水の中で止まったまま(string model)
    {
        // 弾性体の計算は刻みが細かいので、テストの時間の上限に収まる短い時間で確かめる。
        using var world = Run(Pool(998.2, model, new(0, -3, 0.15)), 0.1);
        var view = world.Look();
        var state = view.Bodies[Box];
        Console.WriteLine($"{model}: z={view.Poses[Box].Position.Z} v={state.Velocity}");
        Assert.Equal(0.15, view.Poses[Box].Position.Z, 0.005);
        Assert.InRange(state.Velocity.Length, 0, 0.02);
    }

    [Theory]
    [InlineData("rigid", 499.1)]
    [InlineData("elastic", 499.1)]
    [InlineData("rigid", 2000)]
    [InlineData("elastic", 2000)]
    public void 水の中の球の動き始めは付加質量を含む理論の加速度になる(string model, double density)
    {
        using var world = Run(Pool(density, model, new(0, -3, 0.2), 0.08, "sphere", 0.4), 0.06);
        var view = world.Look();
        var time = 0.06;
        // 浮力と重さの差を、質量と付加質量（球では押しのけた水の半分）で割る。
        var expected = 9.81 * (998.2 - density) / (density + 0.5 * 998.2) * time;
        Console.WriteLine($"{model} {density}: v={view.Bodies[Box].Velocity.Z} theory={expected}");
        Assert.Equal(expected, view.Bodies[Box].Velocity.Z, Math.Abs(expected) * 0.15);
    }

    [Theory]
    [InlineData("rigid")]
    [InlineData("elastic")]
    public void 水の半分の密度の立方体は中心を水面にして浮いたままになる(string model)
    {
        using var world = Run(Pool(499.1, model, new(0, -3, 0.2), 0.1, "box", 0.2), 0.06);
        var view = world.Look();
        // 立方体の分だけ、水面が上がる。
        var level = 0.2 + 0.1 * 0.1 * 0.05 / (0.4 * 0.4);
        Console.WriteLine($"{model}: z={view.Poses[Box].Position.Z} level={level} v={view.Bodies[Box].Velocity} dE={view.Total.EnergyError}");
        Assert.Equal(level, view.Poses[Box].Position.Z, 0.008);
        Assert.InRange(view.Bodies[Box].Velocity.Length, 0, 0.08);
    }
}
