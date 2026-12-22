using UniPhys.Core;
using UniPhys.Physics.Fields;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>重力が弱い時の一般相対論。合格とする差は docs/plan/M7.md の値。</summary>
public sealed class PostNewtonianTests
{
    [Fact]
    public void Mercury_perihelion_turns_43_arcseconds_a_century() => Assert.Equal(42.98, GravityScenarios.Mercury(), 0.043);

    [Fact]
    public void Heavy_binary_turns_as_the_total_mass_tells() => Assert.Equal(1, GravityScenarios.BinaryPrecession(), 0.01);

    [Fact]
    public void Starlight_grazing_the_sun_bends() => Assert.Equal(1.7512, GravityScenarios.SunDeflection(), 0.0175);

    [Fact]
    public void Radio_waves_are_delayed_near_the_sun() => Assert.Equal(1, GravityScenarios.Shapiro(), 0.01);

    [Fact]
    public void Navigation_satellites_run_fast() => Assert.Equal(38.5, GravityScenarios.Navigation(), 0.385);

    [Fact]
    public void Gyroscope_axis_drifts_in_orbit()
    {
        var (geodetic, dragging) = GravityScenarios.GravityProbe();
        Assert.Equal(6604, geodetic, 66.0);
        Assert.Equal(40.8, dragging, 0.41);
    }

    [Fact]
    public void Spinning_mass_drags_the_plane_of_an_orbit() => Assert.Equal(1, GravityScenarios.PlaneDragging(), 0.01);

    [Fact]
    public void Gravitational_waves_carry_the_energy_the_orbit_loses()
    {
        var (power, loss) = GravityScenarios.Waves();
        Assert.Equal(1, power, 0.01);
        Assert.Equal(1, loss, 0.01);
        Assert.Equal(1, GravityScenarios.Inspiral(), 0.01);
    }

    /// <summary>円を描く連星を真上から見た波は、軌道の2倍の振動数で、2つの偏りの大きさが等しい。真横からは片方だけが半分の大きさで見える。</summary>
    [Fact]
    public void Wave_strain_depends_on_the_direction()
    {
        const double mass = 1e30, a = 1e9, far = 1e20;
        var speed = Math.Sqrt(PostNewtonianSolver.Gravity * 2 * mass / a) / 2;
        var solver = new PostNewtonianSolver([new(mass, new(a / 2, 0, 0), new(0, speed, 0)), new(mass, new(-a / 2, 0, 0), new(0, -speed, 0))]);
        var full = 4 * PostNewtonianSolver.Gravity * PostNewtonianSolver.Gravity * mass * mass / (Math.Pow(solver.LightSpeed, 4) * a * far);
        Assert.Equal(-1, solver.WaveStrain(new(0, 0, far), Vector3D.UnitX).Plus / full, 1e-3);
        Assert.Equal(0.5, Math.Abs(solver.WaveStrain(new(0, far, 0), Vector3D.UnitX).Plus) / full, 1e-3);
        for (var i = 0; i < 100; i++)
            solver.Step(2 * Math.PI * solver.ShortestTime / 800);
        // 1/8 周の後。
        var (plus, cross) = solver.WaveStrain(new(0, 0, far), Vector3D.UnitX);
        Assert.Equal(0, plus / full, 2e-3);
        Assert.Equal(1, Math.Abs(cross) / full, 1e-3);
    }

    /// <summary>3つの物体が互いに引き合っても、運動量とエネルギーは、省いた次数の大きさまで変わらない。光速を無限大にすると、ニュートンの運動になる。</summary>
    [Theory]
    [InlineData(Electromagnetism.LightSpeed)]
    [InlineData(double.PositiveInfinity)]
    public void Momentum_and_energy_are_kept(double lightSpeed)
    {
        const double mass = 1e30, a = 1e10;
        var v = Math.Sqrt(PostNewtonianSolver.Gravity * mass / a);
        var solver = new PostNewtonianSolver([new(mass, Vector3D.Zero, new(0, -0.1 * v, 0)), new(0.1 * mass, new(a, 0, 0), new(0, v, 0)), new(0.05 * mass, new(0, 3 * a, 0), new(-0.6 * v, 0, 0.1 * v))], lightSpeed);
        var before = solver.Totals();
        for (var i = 0; i < 2000; i++)
            solver.Step(0.05 * a / v);
        var after = solver.Totals();
        // 1次の効果は 10⁻⁶ ほどで、2次の効果はさらにその2乗になる。
        Assert.Equal(1, after.Energy / before.Energy, 1e-9);
        Assert.InRange((after.Momentum - before.Momentum).Length / (mass * v), 0, 1e-10);
        if (double.IsInfinity(lightSpeed))
            Assert.All(solver.ClockDelays, d => Assert.Equal(0, d));
    }
}
