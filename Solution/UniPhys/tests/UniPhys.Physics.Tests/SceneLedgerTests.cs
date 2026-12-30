using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>条件で出入りし、動く物があるシーンでも、系の外との出入りを差し引いて保存則を確かめる。</summary>
public sealed partial class SceneRuleTests
{
    /// <summary>倍精度の丸めの大きさ（√ε）。解き方と帳簿が正しければ、残る差はこの大きさまでになる。</summary>
    private static readonly double Rounding = Math.Sqrt(double.BitIncrement(1) - 1);

    [Fact]
    public void 条件で現れた箱の分は出入りに数え運動量とエネルギーのずれを確かめる()
    {
        var scene = Build([.. Solid(Box, "出る箱", "box", new(0, -3, 0.5), 0.2, "rigid", TraitKeys.Presence), .. Appearing(Box, 0.1)]);
        using var world = Run(scene, 0.3);
        var total = world.Look().Total;
        Assert.Equal(8, total.Exchange.Mass, 6);
        Assert.InRange(total.MassError, -Rounding, Rounding);
        Assert.InRange(total.MomentumError, 0, Rounding);
        Assert.InRange(Math.Abs(total.EnergyError), 0, Rounding);
    }

    [Theory]
    [InlineData("rigid")]
    [InlineData("elastic")]
    public void 条件で動く物が加えた分を差し引いて確かめる(string model)
    {
        var scene = Build(
            [.. Solid(Box, "動く球", "sphere", new(0, -3, 1), 0.2, model, TraitKeys.Motion),
             Set(Box, TraitKeys.Motion, "action", Text("point")), Set(Box, TraitKeys.Motion, "point", Vector(0.5, -3, 1)),
             Set(Box, TraitKeys.Motion, "speed", Real(1))]);
        using var world = Run(scene, 0.25);
        var total = world.Look().Total;
        // 重力を支える分と、横へ動かす分を、条件から受けている。
        Assert.True(total.Exchange.ReceivedMomentum.Length > 0);
        Assert.InRange(total.MomentumError, 0, Rounding);
        Assert.InRange(Math.Abs(total.EnergyError), 0, Rounding);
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
        // 球の持ち分を含まないので、箱の運動量と、受けた分は一致する。
        Assert.Equal(box.Mass * box.Velocity.X, view.Total.Exchange.ReceivedMomentum.X, Rounding * box.Mass);
        Assert.InRange(view.Total.MomentumError, 0, Rounding);
    }

    [Fact]
    public void 重い物を上に積んだ山は解き切れて静止しエネルギーがずれない()
    {
        // 上ほど重い積み重ねは、点を1つずつ直す方法では力が少しずつしか伝わらず、解き残すと滑り続ける。
        Guid[] stack = [Guid.NewGuid(), Guid.NewGuid(), Guid.NewGuid(), Guid.NewGuid(), Guid.NewGuid()];
        var scene = Build([.. stack.SelectMany((id, i) => (SceneEdit[])
            [.. Solid(id, $"箱{i}", "box", new(0, -3, 0.1 + 0.2 * i), 0.2, "rigid"), Set(id, TraitKeys.Dynamics, "density", Real(100 * Math.Pow(4, i)))])]);
        using var world = Run(scene, 0.5);
        var view = world.Look();
        // 倍精度の丸め（√ε）の大きさまで静止する。
        var still = Math.Sqrt(double.BitIncrement(1) - 1);
        Assert.All(stack, id => Assert.InRange(view.Bodies[id].Velocity.Length, 0, still));
        Assert.InRange(Math.Abs(view.Total.EnergyError), 0, still);
    }

    [Fact]
    public void 条件で止めている物の位置エネルギーは元の重さで数える()
    {
        // 固定した物を条件で出し消しする時は、計算の上で重くする。表示には、その重さを混ぜない。
        var scene = Build([.. Solid(Box, "仕切り", "box", new(0, -3, 2), 0.2, "fixed", TraitKeys.Presence), .. Appearing(Box, 10, "disappear")]);
        using var world = Run(scene, 0.01);
        var view = world.Look();
        Assert.Equal(8, view.Bodies[Box].Mass, 1e-9);
        var heights = world.Look().Poses;
        var sum = new[] { Walker, Box }.Sum(id => 9.81 * view.Bodies[id].Mass * (heights.TryGetValue(id, out var pose) ? pose.Position.Z : 2));
        Assert.Equal(sum, view.Total.PotentialEnergy, 1e-6 * sum);
    }
}
