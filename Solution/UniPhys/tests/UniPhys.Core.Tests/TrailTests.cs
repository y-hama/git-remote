using System.Collections.Immutable;

namespace UniPhys.Core.Tests;

public sealed class TrailTests
{
    private static readonly Guid Ball = Guid.NewGuid();

    /// <summary>半径の無い点が、重力で落ちる時の状態。</summary>
    private static WorldView At(double t)
    {
        var p = new Vector3D(t, 0, 5 - 4.9 * t * t);
        return new(ImmutableDictionary<Guid, Pose>.Empty.Add(Ball, new(p, QuaternionD.Identity)),
            ImmutableDictionary<Guid, BodyReport>.Empty.Add(Ball, new(default, default, 2, 0, 0) { Center = p }), new WorldReport(0, 0, 0, 0, 0, 0, 0));
    }

    [Fact]
    public void 重心は覚えた状態の間を補い_誤差の見積もりは放物線の理論と合う()
    {
        var scene = Scene.Create() with { Nodes = ImmutableDictionary<Guid, SceneNode>.Empty.Add(Ball, new SceneObject(Ball, "球")), Roots = [Ball] };
        var history = new History();
        const double step = 0.05;
        for (var k = 0; k <= 20; k++)
            history.Add(k * step, At(k * step));

        var middle = Trail.CenterAt(scene, history, Ball, 10.5 * step)!.Value;
        var exact = At(10.5 * step).Bodies[Ball].Center!.Value;
        // 放物線を直線で補う誤差は、区間の中央で g dt² / 8。
        Assert.Equal(9.8 * step * step / 8, (middle - exact).Length, 9);
        Assert.Equal(9.8 * step * step / 8, Trail.InterpolationError(scene, history, Ball), 9);
        Assert.Equal(middle, history.At(10.5 * step)!.Bodies[Ball].Center!.Value);
        Assert.NotEmpty(Trail.Strokes(scene, history, Ball, 0.5, new(0, -10, 0), 0.001));
    }

    [Fact]
    public void 動かない物には軌跡を出さない()
    {
        var scene = Scene.Create() with { Nodes = ImmutableDictionary<Guid, SceneNode>.Empty.Add(Ball, new SceneObject(Ball, "球")), Roots = [Ball] };
        var history = new History();
        history.Add(0, At(0));
        history.Add(1, At(0));
        Assert.Empty(Trail.Strokes(scene, history, Ball, 0.5, new(0, -10, 0), 0.001));
    }
}
