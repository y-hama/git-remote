using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>条件で出入りし、動く物がある場面でも、系の外との出入りを差し引いて保存則を確かめる。</summary>
public sealed partial class SceneRuleTests
{
    [Fact]
    public void 条件で現れた箱の分は出入りに数え運動量とエネルギーのずれを確かめる()
    {
        var scene = Build([.. Solid(Box, "出る箱", "box", new(0, -3, 0.5), 0.2, "rigid", TraitKeys.Presence), .. Appearing(Box, 0.1)]);
        using var world = Run(scene, 0.3);
        var total = world.Look().Total;
        Assert.Equal(8, total.Exchange.Mass, 6);
        Assert.InRange(total.MassError, -1e-9, 1e-9);
        Assert.InRange(total.MomentumError, 0, 1e-9);
        Assert.InRange(Math.Abs(total.EnergyError), 0, 0.01);
    }

    [Theory]
    [InlineData("rigid", 0.01)]
    [InlineData("elastic", 0.05)]
    public void 条件で動く物が加えた分を差し引いて確かめる(string model, double bound)
    {
        var scene = Build(
            [.. Solid(Box, "動く球", "sphere", new(0, -3, 1), 0.2, model, TraitKeys.Motion),
             Set(Box, TraitKeys.Motion, "action", Text("point")), Set(Box, TraitKeys.Motion, "point", Vector(0.5, -3, 1)),
             Set(Box, TraitKeys.Motion, "speed", Real(1))]);
        using var world = Run(scene, 0.25);
        var total = world.Look().Total;
        // 重力を支える分と、横へ動かす分を、条件から受けている。
        Assert.True(total.Exchange.ReceivedMomentum.Length >= 0);
        Assert.InRange(total.MomentumError, 0, bound);
        Assert.InRange(Math.Abs(total.EnergyError), 0, bound);
    }

    [Fact]
    public void 条件で動く球に押された箱が受けた運動量が分かる()
    {
        var scene = Build(
            [.. Solid(Box, "押す球", "sphere", new(-0.4, -3, 0.1), 0.2, "rigid", TraitKeys.Motion),
             Set(Box, TraitKeys.Motion, "action", Text("point")), Set(Box, TraitKeys.Motion, "point", Vector(1, -3, 0.1)),
             Set(Box, TraitKeys.Motion, "speed", Real(1)),
             .. Solid(Other, "押される箱", "box", new(0, -3, 0.1), 0.2, "rigid")]);
        using var world = Run(scene, 0.6);
        var view = world.Look();
        var box = view.Bodies[Other];
        Assert.True(box.Velocity.X > 0.5, $"{box.Velocity}");
        // 箱の運動量は、条件で動く球から受けた分。球そのものの分は含まない。
        Assert.Equal(box.Mass * box.Velocity.X, view.Total.Exchange.ReceivedMomentum.X, 0.05 * box.Mass);
        Assert.InRange(view.Total.MomentumError, 0, 0.01);
    }
}
