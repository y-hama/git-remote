using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Fields;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>粒で表した気体の星。合格とする差は docs/plan/M9.md の Q-10〜Q-13。</summary>
public sealed class GasStarTests
{
    /// <summary>つり合った星の揺れの周期は、星の脈動の式（γ = 5/3 のポリトロープの基本振動）の値に合う。</summary>
    [Fact]
    public void Star_swells_and_shrinks_at_the_period_of_theory()
    {
        var (period, error) = GasStarScenarios.Breathe(3000);
        Assert.InRange(period / 3.8197, 0.96, 1.04);
        Assert.True(error < 1e-4, $"{error}");
    }

    [Theory]
    [InlineData(0.7)]
    [InlineData(0.8)]
    public void Black_hole_strips_the_published_share_of_a_star(double depth) =>
        Assert.InRange(GasStarScenarios.Torn(2000, 1e4, depth, 47) - GasStarScenarios.Published(depth), -0.1, 0.1);

    /// <summary>向かい合ってぶつかる冷たい気体の密度は、遅くても光速に近くても、厳密解に合う。</summary>
    [Theory]
    [InlineData(0.01)]
    [InlineData(0.5)]
    public void Colliding_gas_is_squeezed_as_the_exact_solution(double speed)
    {
        var (density, exact, error) = GasStarScenarios.Crash(20_000, speed);
        Assert.InRange(density / exact, 0.93, 1.07);
        Assert.True(error < 0.02, $"{error}");
    }

    /// <summary>圧力も重力も無い1粒は、回転するブラックホールのまわりの測地線を進む。</summary>
    [Fact]
    public void Lone_grain_follows_a_geodesic()
    {
        var space = new KerrSpace(0.9);
        var world = new Vector3D(10, 0, 0);
        var speed = space.Orbit(10, 1) * 10;
        var rate = space.Rate(world, new(0, speed, 0))!.Value;
        var (time, move) = space.ToRegular(world, rate, new Vector3D(0, speed * rate, 0));
        var at = space.ToRegular(world);
        var (f, l) = space.Pull(at, space.Radius(at));
        var solver = new GasBallSolver([new(1, at, move + l * (f * (time + Vector3D.Dot(l, move))), 0)], 5.0 / 3, 0, space);
        // 円軌道の1周。
        solver.Advance(2 * Math.PI / space.Orbit(10, 1));
        Assert.True((space.ToWorld(solver.Read()[0].State.Position) - world).Length < 1e-3, $"{space.ToWorld(solver.Read()[0].State.Position)}");
    }

    /// <summary>まっすぐ落ちる星は、引き伸ばされて、すべてブラックホールに落ちる。</summary>
    [Fact]
    public void Star_falling_straight_is_swallowed_whole()
    {
        var unit = 1e7 * StarField.Sun * Units.GravitationalRadius;
        var (scene, star) = Scene(1e7 * StarField.Sun, new(6 * unit, 0, 0), new(-1e8, 0, 0));
        using var world = new GasStarWorld(scene);
        Assert.InRange(world.Look().Bodies[star].GasStar!.Whole / StarField.Sun, 0.98, 1.01);
        for (var i = 0; i < 100; i++)
            world.Step();
        Assert.Null(world.Halt);
        Assert.InRange(world.Look().Bodies[star].GasStar!.Swallowed / StarField.Sun, 0.999, 1.001);
    }

    [Fact]
    public void Impossible_stars_are_refused()
    {
        string Refusal(double hole, Vector3D at, Vector3D velocity) => Assert.Throws<WorldException>(() => new GasStarWorld(Scene(hole, at, velocity).Scene)).Error.Property!;
        var far = new Vector3D(1e12, 0, 0);
        Assert.Equal("gasStar.mass", Refusal(50 * StarField.Sun, far, default));
        Assert.Equal("gasStar.velocity", Refusal(1e6 * StarField.Sun, far, new(3e8, 0, 0)));
        Assert.Equal("position", Refusal(1e6 * StarField.Sun, new(1e9, 0, 0), default));
    }

    private static (Scene Scene, Guid Star) Scene(double mass, Vector3D at, Vector3D velocity)
    {
        var (hole, star) = (Guid.NewGuid(), Guid.NewGuid());
        return (SceneEditor.Apply(Core.Scene.Create(SceneScale.Macro), new SceneEdit.Batch([new SceneEdit.AddObject(hole, "ブラックホール", null, [TraitKeys.BlackHole]),
            new SceneEdit.SetProperty(hole, TraitKeys.BlackHole, "mass", new PropertyValue.Real(mass)),
            new SceneEdit.AddObject(star, "星", null, [TraitKeys.GasStar]), new SceneEdit.SetPose(star, new(at, QuaternionD.Identity)),
            new SceneEdit.SetProperty(star, TraitKeys.GasStar, "count", new PropertyValue.Real(600)), new SceneEdit.SetProperty(star, TraitKeys.GasStar, "velocity", new PropertyValue.Vector(velocity))])).Scene, star);
    }
}
