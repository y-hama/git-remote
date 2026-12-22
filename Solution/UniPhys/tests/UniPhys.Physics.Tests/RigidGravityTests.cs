using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>万有引力と支点（docs/plan/M2.md の G-1、G-2）。</summary>
public sealed class RigidGravityTests
{
    private const double newton = 6.67430e-11, g = 9.80665;

    private static ContinuumBody Body(SolidShape shape, Pose pose, double density, Vector3D velocity = default, Vector3D spin = default)
    {
        var reach = Vector3D.One * shape.Radius;
        return new(new(density, 1e10, 0.3), _ => true, pose.Position - reach, pose.Position + reach, p => velocity + Vector3D.Cross(spin, p - pose.Position)) { Exact = (shape, pose) };
    }

    private static RigidSolver Solver(Vector3D gravity, params ContinuumBody[] bodies) => new(bodies, [.. bodies.Select(_ => 1.0)], gravity: gravity);
    private static double Energy(RigidSolver s) => s.Totals().Sum(t => t.Energy) + s.Attraction + s.Heat;
    private static ConservedTotals Sum(RigidSolver s) => s.Totals().Aggregate((a, b) => a + b);

    /// <summary>離心率 0.5 の楕円軌道で、近点から始める。1周の間の位置をケプラーの式と比べる。</summary>
    [Fact]
    public void Two_bodies_follow_a_kepler_orbit()
    {
        const double axis = 1.5e11, e = 0.5, density = 5000;
        SolidShape sun = SolidShape.Sphere(4.6e8), earth = SolidShape.Sphere(6.4e6);
        var (big, small) = (sun.Volume * density, earth.Volume * density);
        var mu = newton * (big + small);
        var speed = Math.Sqrt(mu / axis * (1 + e) / (1 - e));
        using var s = Solver(default, Body(sun, Pose.Identity, density, new(0, -speed * small / (big + small), 0)),
            Body(earth, new(new(axis * (1 - e), 0, 0), QuaternionD.Identity), density, new(0, speed * big / (big + small), 0)));
        var period = 2 * Math.PI * Math.Sqrt(axis * axis * axis / mu);
        var before = Energy(s);
        const int parts = 12;
        for (var i = 1; i <= parts; i++)
        {
            s.Run(period / parts);
            var mean = 2 * Math.PI * i / parts;
            var eccentric = mean;
            for (var k = 0; k < 50; k++)
                eccentric -= (eccentric - e * Math.Sin(eccentric) - mean) / (1 - e * Math.Cos(eccentric));
            var expected = new Vector3D(axis * (Math.Cos(eccentric) - e), axis * Math.Sqrt(1 - e * e) * Math.Sin(eccentric), 0);
            Assert.InRange((s.Bounds(1).Center - s.Bounds(0).Center - expected).Length / axis, 0, 1e-3);
        }
        s.Run(period * 99);
        Assert.InRange(Energy(s) / before - 1, -1e-5, 1e-5);
    }

    /// <summary>剛体振り子。振れ幅 60° の周期は、楕円積分で決まる。</summary>
    [Fact]
    public void Pendulum_period_matches_the_elliptic_integral()
    {
        const double half = 0.5, amplitude = Math.PI / 3;
        var shape = SolidShape.Box(new(0.02, 0.02, half));
        // 上端を原点に留め、X 方向へ傾けて放す。
        var tilt = QuaternionD.FromEuler(new(0, -amplitude, 0));
        var body = Body(shape, new(tilt.Rotate(new(0, 0, -half)), tilt), 7800) with { Pivot = Vector3D.Zero };
        using var s = Solver(new(0, 0, -g), body);
        var before = Energy(s);
        var moment = shape.Inertia.YY + half * half;
        var (a, b) = (1.0, Math.Cos(amplitude / 2));
        for (var i = 0; i < 20; i++)
            (a, b) = ((a + b) / 2, Math.Sqrt(a * b));
        var period = 2 * Math.PI * Math.Sqrt(moment / (g * half)) / a;
        // 1/4 周期ごとに、真下を通る。10 周期の後の時刻のずれを測る。
        s.Run(period * 10.25);
        var (center, _) = s.Bounds(0);
        var rate = s.Speed(0).Angular.Y;
        Assert.InRange(Math.Atan2(center.X, -center.Z) / Math.Abs(rate) / (10.25 * period), -1e-3, 1e-3);
        Assert.InRange(center.Length, half - 1e-12, half + 1e-12);
        Assert.InRange((Energy(s) - before) / s.Totals()[0].KineticEnergy, -1e-3, 1e-3);
        // 支点と重力から受けた分を除くと、運動量と角運動量は釣り合う。
        Assert.InRange((Sum(s).Momentum - s.Outside.Momentum).Length, 0, 1e-9 * s.Totals()[0].Mass);
    }

    /// <summary>細長い物体どうしの引力。向きも変わるが、運動量、角運動量、エネルギーは変わらない。</summary>
    [Fact]
    public void Quadrupole_attraction_conserves_everything()
    {
        const double density = 5000;
        var (rod, box) = (SolidShape.Cylinder(1e5, 1e6), SolidShape.Box(new(8e5, 3e5, 2e5)));
        var turn = QuaternionD.FromEuler(new(0.3, 0.9, 0.2));
        var speed = Math.Sqrt(newton * density * (rod.Volume + box.Volume) / 5e6);
        using var s = Solver(default, Body(rod, new(Vector3D.Zero, turn), density), Body(box, new(new(5e6, 0, 0), turn), density, new(0, 0.9 * speed, 0.1 * speed)));
        var (before, energy) = (Sum(s), Energy(s));
        s.Run(3 * 2 * Math.PI * 5e6 / speed);
        var after = Sum(s);
        Assert.True(s.Speed(0).Angular.Length > 0, "四重極の引力で回り始める");
        Assert.InRange((after.Momentum - before.Momentum).Length / before.Momentum.Length, 0, 1e-9);
        Assert.InRange((after.AngularMomentum - before.AngularMomentum).Length / before.AngularMomentum.Length, 0, 1e-6);
        Assert.InRange((Energy(s) - energy) / before.KineticEnergy, -1e-3, 1e-3);
    }

    /// <summary>支点が2つあれば、それらを結ぶ軸のまわりにだけ回る。</summary>
    [Fact]
    public void Two_pivots_make_an_axis()
    {
        var half = new Vector3D(0.5, 0.02, 0.5);
        var pose = new Pose(new(0.5, 0, 0), QuaternionD.Identity);
        ContinuumBody Door(Vector3D pivot, double z) => Body(SolidShape.Box(new(0.5, 0.02, 0.25)), new(new(0.5, 0, z), QuaternionD.Identity), 700, spin: default) with { Pivot = pivot };
        using var s = new RigidSolver([Door(new(0, 0, 0.5), 0.25), Door(new(0, 0, -0.5), -0.25)], [1, 1], [0, 0], new(0, -g * 0.1, -g));
        s.Run(0.5);
        Assert.InRange(s.Speed(0).Angular.Z, -20, -0.5);
        Assert.InRange(new Vector3D(s.Speed(0).Angular.X, s.Speed(0).Angular.Y, 0).Length, 0, 1e-12);
        Assert.InRange(s.Placement(1).Transform(new(0, 0, -0.5)).Length, 0.5 - 1e-9, 0.5 + 1e-9);
    }
}
