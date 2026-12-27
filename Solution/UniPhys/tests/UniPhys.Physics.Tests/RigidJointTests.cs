using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>物体どうしをつなぐ関節（docs/specification/08_rigid_gravity.md の「関節」）。</summary>
public sealed class RigidJointTests
{
    private const double g = 9.80665, density = 1000;
    private static readonly Vector3D down = new(0, 0, -g);

    private static ContinuumBody Body(SolidShape shape, Pose pose, Vector3D velocity = default, Vector3D spin = default, bool still = false, double friction = 0.5)
    {
        var reach = Vector3D.One * shape.Radius;
        return new(new(density, 1e10, 0.3), p => shape.Look(pose.Inverse().Transform(p)).Distance < 0, pose.Position - reach, pose.Position + reach, p => velocity + Vector3D.Cross(spin, p - pose.Position))
        {
            Exact = (shape, pose), Fixed = still, Contact = new(friction, 0),
        };
    }

    private static Pose At(double x, double y, double z) => new(new(x, y, z), QuaternionD.Identity);
    private static RigidSolver Solver(Vector3D gravity, ContinuumBody[] bodies, params RigidJoint[] joints) => new(bodies, [.. bodies.Select(_ => 0.01)], gravity: gravity, joints: joints);
    private static double Energy(RigidSolver s) => s.Totals().Sum(t => t.Energy) + s.Attraction + s.Heat - s.Work;

    /// <summary>関節の位置が、2つの物体から見てずれた距離。</summary>
    private static double Gap(RigidSolver s, RigidJoint j)
    {
        Vector3D Point(int body) => body == RigidJoint.Space ? j.Point : s.Placement(body).Transform(j.Point);
        return (Point(j.First) - Point(j.Second)).Length;
    }

    /// <summary>関節の軸が、2つの物体から見てずれた角度。</summary>
    private static double Skew(RigidSolver s, RigidJoint j)
    {
        Vector3D Axis(int body) => body == RigidJoint.Space ? j.Axis : s.Placement(body).Rotation.Rotate(j.Axis);
        return Vector3D.Cross(Axis(j.First), Axis(j.Second)).Length;
    }

    /// <summary>外からの力積を除いた、運動量と角運動量の変化。</summary>
    private static (double Momentum, double Angular) Drift(RigidSolver s, ConservedTotals before)
    {
        var after = s.Totals().Aggregate((a, b) => a + b);
        return ((after.Momentum - before.Momentum - s.Outside.Momentum).Length, (after.AngularMomentum - before.AngularMomentum - s.Outside.Angular).Length);
    }

    private static ConservedTotals Sum(RigidSolver s) => s.Totals().Aggregate((a, b) => a + b);

    /// <summary>力積への応答は、つないだ物まで含む。モーターが角度を保っていれば、2つを一体にした物と同じになる。水を解く時に使う。</summary>
    [Fact]
    public void Response_to_impulses_includes_the_joined_bodies()
    {
        var box = SolidShape.Box(new(0.1, 0.05, 0.05));
        ContinuumBody[] bodies = [Body(box, At(-0.1, 0, 0)), Body(box, At(0.1, 0, 0))];
        var held = new RigidJoint(JointKind.Hinge, 0, 1, default, Vector3D.UnitY) { Motor = new JointMotor.Placing(0, 1, 100) };
        using var jointed = Solver(default, bodies, held);
        using var free = Solver(default, bodies, held with { Motor = null });
        using var whole = new RigidSolver(bodies, [0.01, 0.01], [0, 0], joints: []);
        var (push, turn) = (new[] { new Vector3D(0, 0, 0.3), default }, new[] { new Vector3D(0, 0.05, 0), default });
        (Vector3D[] Velocity, Vector3D[] Angular) Respond(RigidSolver solver, int[] ids, Vector3D[] impulses, Vector3D[] turns)
        {
            var (v, w) = (new Vector3D[ids.Length], new Vector3D[ids.Length]);
            solver.Respond(ids, impulses, turns, v, w, 0.01);
            return (v, w);
        }
        // 一体の方は、同じ力積を、全体の重心への力積とモーメントにして加える。
        var one = Respond(whole, [0], [push[0]], [turn[0] + Vector3D.Cross(new(-0.1, 0, 0), push[0])]);
        var (v, w) = Respond(jointed, [0, 1], push, turn);
        for (var i = 0; i < 2; i++)
        {
            var expected = one.Velocity[0] + Vector3D.Cross(one.Angular[0], new(i == 0 ? -0.1 : 0.1, 0, 0));
            Assert.InRange((v[i] - expected).Length, 0, 1e-9);
            Assert.InRange((w[i] - one.Angular[0]).Length, 0, 1e-9);
        }
        var loose = Respond(free, [0, 1], push, turn);
        // 折れ曲がれる時は、一体の物とは違う動きになる。
        Assert.True((loose.Angular[0] - loose.Angular[1]).Length > 0.1);
        // 関節が許さない向きには、ずれない。
        Vector3D End(int i) => loose.Velocity[i] + Vector3D.Cross(loose.Angular[i], new(i == 0 ? 0.1 : -0.1, 0, 0));
        Assert.InRange((End(0) - End(1)).Length, 0, 1e-9);
    }

    /// <summary>大きく振れる二重振り子を、角度2つの運動方程式を別に解いた答えと比べる。</summary>
    [Fact]
    public void Double_pendulum_follows_the_lagrange_equations()
    {
        const double h = 0.25, l = 2 * h, time = 2;
        var rod = SolidShape.Box(new(h, 0.02, 0.02));
        RigidJoint[] joints = [new(JointKind.Hinge, RigidJoint.Space, 0, default, Vector3D.UnitY), new(JointKind.Hinge, 0, 1, new(l, 0, 0), Vector3D.UnitY)];
        using var s = Solver(down, [Body(rod, At(h, 0, 0)), Body(rod, At(3 * h, 0, 0))], joints);
        var (before, start) = (Energy(s), Sum(s));

        // 質量で割った慣性。角度は真下から測る。
        var own = rod.Inertia.YY + h * h;
        (double, double, double, double) Slope((double A, double B, double U, double V) x)
        {
            var (sin, cos) = Math.SinCos(x.A - x.B);
            var (m11, m12, m22) = (own + l * l, l * h * cos, own);
            var p = -l * h * sin * x.V * x.V - (h + l) * g * Math.Sin(x.A);
            var q = l * h * sin * x.U * x.U - h * g * Math.Sin(x.B);
            var d = m11 * m22 - m12 * m12;
            return (x.U, x.V, (m22 * p - m12 * q) / d, (m11 * q - m12 * p) / d);
        }
        (double A, double B, double U, double V) y = (Math.PI / 2, Math.PI / 2, 0, 0);
        const int steps = 200_000;
        const double dt = time / steps;
        for (var i = 0; i < steps; i++)
        {
            static (double, double, double, double) Add((double A, double B, double U, double V) a, (double A, double B, double U, double V) b, double f) => (a.A + b.A * f, a.B + b.B * f, a.U + b.U * f, a.V + b.V * f);
            var k1 = Slope(y);
            var k2 = Slope(Add(y, k1, dt / 2));
            var k3 = Slope(Add(y, k2, dt / 2));
            var k4 = Slope(Add(y, k3, dt));
            y = Add(Add(Add(Add(y, k1, dt / 6), k2, dt / 3), k3, dt / 3), k4, dt / 6);
        }

        for (var i = 0; i < 480; i++)
        {
            s.Run(time / 480);
            Assert.All(joints, j => Assert.InRange(Gap(s, j) + Skew(s, j), 0, 1e-9));
        }
        var elbow = new Vector3D(l * Math.Sin(y.A), 0, -l * Math.Cos(y.A));
        var tip = elbow + new Vector3D(l * Math.Sin(y.B), 0, -l * Math.Cos(y.B));
        Assert.InRange((s.Placement(0).Transform(new(l, 0, 0)) - elbow).Length / l, 0, 0.01);
        Assert.InRange((s.Placement(1).Transform(new(2 * l, 0, 0)) - tip).Length / l, 0, 0.01);
        Assert.InRange((Energy(s) - before) / Sum(s).KineticEnergy, -2e-3, 2e-3);
        var (momentum, angular) = Drift(s, start);
        Assert.InRange(momentum, 0, 1e-9);
        Assert.InRange(angular, 0, 1e-9);
    }

    /// <summary>刻みを半分にすると、位置の誤差は 1/4 になる。</summary>
    [Fact]
    public void Joint_error_falls_with_the_square_of_the_step()
    {
        Vector3D End(double step)
        {
            var rod = SolidShape.Box(new(0.25, 0.02, 0.02));
            using var s = Solver(down, [Body(rod, At(0.25, 0, 0)), Body(rod, At(0.75, 0, 0))],
                new RigidJoint(JointKind.Ball, RigidJoint.Space, 0, default, Vector3D.UnitX), new RigidJoint(JointKind.Ball, 0, 1, new(0.5, 0, 0), Vector3D.UnitX));
            for (var i = 0; i < Math.Round(0.5 / step); i++)
                s.Run(step);
            return s.Placement(1).Transform(new(1, 0, 0));
        }
        var (a, b, c) = (End(1.0 / 500), End(1.0 / 1000), End(1.0 / 2000));
        Assert.InRange((a - b).Length / (b - c).Length, 3.5, 4.5);
    }

    /// <summary>空中の、玉の関節の鎖。関節の力は、全体の運動量と角運動量を変えない。</summary>
    [Fact]
    public void Free_chain_keeps_momentum_and_energy()
    {
        var box = SolidShape.Box(new(0.2, 0.05, 0.08));
        var bodies = Enumerable.Range(0, 5).Select(i => Body(box, At(0.4 * i, 0, 0), new(0, i % 2, 0.3 * i), i == 2 ? new(5, 1, 2) : default)).ToArray();
        var joints = Enumerable.Range(0, 4).Select(i => new RigidJoint(JointKind.Ball, i, i + 1, new(0.4 * i + 0.2, 0, 0), Vector3D.UnitX)).ToArray();
        using var s = Solver(default, bodies, joints);
        var (start, energy) = (Sum(s), Energy(s));
        for (var i = 0; i < 480; i++)
            s.Run(1.0 / 240);
        var (momentum, angular) = Drift(s, start);
        Assert.InRange(momentum / start.Momentum.Length, 0, 1e-12);
        Assert.InRange(angular / start.AngularMomentum.Length, 0, 1e-10);
        Assert.InRange(Energy(s) / energy - 1, -1e-3, 1e-3);
        Assert.All(joints, j => Assert.InRange(Gap(s, j), 0, 1e-10));
    }

    /// <summary>4本の棒の輪。条件の一部が重なっていても、輪は崩れず、平行四辺形のまま振り子として動く。</summary>
    [Fact]
    public void Closed_loop_moves_as_a_parallelogram()
    {
        const double h = 0.3;
        var (side, bar) = (SolidShape.Box(new(0.02, 0.02, h)), SolidShape.Box(new(h, 0.02, 0.02)));
        RigidJoint Hinge(int a, int b, double x, double z) => new(JointKind.Hinge, a, b, new(x, 0, z), Vector3D.UnitY);
        RigidJoint[] joints = [Hinge(RigidJoint.Space, 0, 0, 0), Hinge(RigidJoint.Space, 1, 2 * h, 0), Hinge(0, 2, 0, -2 * h), Hinge(1, 2, 2 * h, -2 * h)];
        // 横棒は回らないので、横に押した速さから、振れる角度が決まる。
        using var s = Solver(down, [Body(side, At(0, 0, -h), default, new(0, -2, 0)), Body(side, At(2 * h, 0, -h), default, new(0, -2, 0)), Body(bar, At(h, 0, -2 * h))], joints);
        var energy = Energy(s);
        var highest = 0.0;
        for (var i = 0; i < 480; i++)
        {
            s.Run(1.0 / 240);
            highest = Math.Max(highest, s.Placement(2).Transform(new(h, 0, -2 * h)).Z + 2 * h);
            Assert.All(joints, j => Assert.InRange(Gap(s, j) + Skew(s, j), 0, 1e-8));
        }
        Assert.InRange(new Vector3D(s.Placement(2).Rotation.X, s.Placement(2).Rotation.Y, s.Placement(2).Rotation.Z).Length, 0, 1e-8);
        var kinetic = energy + density * g * (2 * side.Volume * h + bar.Volume * 2 * h);
        var rise = kinetic / (density * g * (side.Volume + bar.Volume));
        Assert.InRange(highest / rise, 0.995, 1.001);
        Assert.InRange((Energy(s) - energy) / kinetic, -2e-3, 2e-3);
    }

    /// <summary>斜めのレールの上の物体は、g sinθ で滑り、向きを変えない。</summary>
    [Fact]
    public void Slider_accelerates_along_its_axis_only()
    {
        const double angle = Math.PI / 6;
        var axis = new Vector3D(Math.Cos(angle), 0, -Math.Sin(angle));
        // 軸から外れた所に重心がある。
        using var s = Solver(down, [Body(SolidShape.Box(new(0.1, 0.05, 0.2)), At(0, 0.1, 0.3))], new RigidJoint(JointKind.Slide, RigidJoint.Space, 0, default, axis));
        for (var i = 0; i < 240; i++)
            s.Run(1.0 / 240);
        var moved = s.Placement(0).Position;
        Assert.InRange((moved - axis * (g * Math.Sin(angle) / 2)).Length, 0, 1e-9);
        Assert.Equal(1, Math.Abs(s.Placement(0).Rotation.W), 1e-12);
        Assert.Equal(g * Math.Sin(angle) / 2, s.JointAt(0).Value, 1e-9);
        // 関節は、重さのうち軸に垂直な分を支える。
        Assert.Equal(1, s.JointAt(0).Force / (density * SolidShape.Box(new(0.1, 0.05, 0.2)).Volume * g * Math.Cos(angle)), 1e-6);
    }

    /// <summary>抵抗だけを受ける回転は、指数で遅くなる。失った分は熱になる。</summary>
    [Fact]
    public void Damping_slows_a_wheel_exponentially()
    {
        var wheel = SolidShape.Cylinder(0.3, 0.05);
        var moment = wheel.Inertia.ZZ * wheel.Volume * density;
        using var s = Solver(default, [Body(wheel, At(0, 0, 0), default, new(0, 0, 8))], new RigidJoint(JointKind.Hinge, RigidJoint.Space, 0, default, Vector3D.UnitZ) { Damping = moment });
        var energy = Energy(s);
        s.Run(1);
        Assert.Equal(8 / Math.E, s.Speed(0).Angular.Z, 8e-4);
        Assert.Equal(energy, Energy(s), energy * 1e-9);
        Assert.Equal(8 * (1 - 1 / Math.E), s.JointAt(0).Value, 1e-3);
    }

    /// <summary>モーターは、決めたトルクで加速し、目指す速さになったらそれを保つ。何回転しても角度を数える。</summary>
    [Fact]
    public void Motor_applies_its_torque_until_the_target_speed()
    {
        var wheel = SolidShape.Cylinder(0.3, 0.05);
        var moment = wheel.Inertia.ZZ * wheel.Volume * density;
        using var s = Solver(default, [Body(wheel, At(0, 0, 0))], new RigidJoint(JointKind.Hinge, RigidJoint.Space, 0, default, Vector3D.UnitZ) { Motor = new JointMotor.Turning(12, 10 * moment) });
        for (var i = 0; i < 120; i++)
            s.Run(1.0 / 240);
        Assert.Equal(5, s.Speed(0).Angular.Z, 1e-9);
        for (var i = 0; i < 360; i++)
            s.Run(1.0 / 240);
        Assert.Equal(12, s.Speed(0).Angular.Z, 1e-9);
        Assert.Equal(moment * 72, s.Work, moment * 72 * 1e-9);
        Assert.Equal(12 * 2 - 12.0 * 12 / 20, s.JointAt(0).Value, 1e-3);
    }

    /// <summary>止まったモーターは、上限のトルクまでは重さを支え、足りなければ腕が下がる。</summary>
    [Theory]
    [InlineData(1.01, true)]
    [InlineData(0.99, false)]
    public void Stopped_motor_holds_up_to_its_torque(double share, bool holds)
    {
        var rod = SolidShape.Box(new(0.25, 0.02, 0.02));
        var needed = rod.Volume * density * g * 0.25;
        using var s = Solver(down, [Body(rod, At(0.25, 0, 0))], new RigidJoint(JointKind.Hinge, RigidJoint.Space, 0, default, Vector3D.UnitY) { Motor = new JointMotor.Turning(0, needed * share) });
        for (var i = 0; i < 240; i++)
            s.Run(1.0 / 240);
        if (holds) Assert.InRange(Math.Abs(s.JointAt(0).Value), 0, 1e-9);
        else Assert.InRange(s.JointAt(0).Value, 0.01, 1);
    }

    /// <summary>範囲の端で、跳ね返らずに止まる。</summary>
    [Theory]
    [InlineData(JointKind.Hinge)]
    [InlineData(JointKind.Ball)]
    public void Arm_stops_at_the_end_of_its_range(JointKind kind)
    {
        const double end = 0.7;
        var rod = SolidShape.Box(new(0.25, 0.02, 0.02));
        // 玉の関節では、棒の向きを軸にして、軸の傾きを限る。
        using var s = Solver(down, [Body(rod, At(0.25, 0, 0))], new RigidJoint(kind, RigidJoint.Space, 0, default, kind == JointKind.Hinge ? Vector3D.UnitY : Vector3D.UnitX) { Range = (kind == JointKind.Hinge ? -0.1 : 0, end) });
        var energy = Energy(s);
        for (var i = 0; i < 360; i++)
        {
            s.Run(1.0 / 240);
            Assert.InRange(s.JointAt(0).Value, -1e-6, end + 1e-4);
        }
        Assert.InRange(s.JointAt(0).Value, end - 1e-4, end + 1e-4);
        Assert.InRange(s.Speed(0).Angular.Length, 0, 1e-6);
        // 落ちた分の位置エネルギーは、すべて熱になる。
        var fallen = rod.Volume * density * g * 0.25 * Math.Sin(end);
        Assert.Equal(1, s.Heat / fallen, 5e-3);
        Assert.InRange((Energy(s) - energy) / fallen, -5e-3, 5e-3);
    }

    /// <summary>関節でつないだ人形を床に落とす。床にめり込まず、関節も外れずに、止まる。</summary>
    [Fact]
    public void Doll_falls_on_the_floor_and_rests()
    {
        var limb = SolidShape.Box(new(0.05, 0.05, 0.15));
        ContinuumBody[] bodies =
        [
            Body(SolidShape.Box(new(5, 5, 0.5)), At(0, 0, -0.5), still: true), Body(SolidShape.Box(new(0.15, 0.08, 0.2)), At(0, 0, 1.2)), Body(SolidShape.Sphere(0.1), At(0, 0, 1.5)),
            Body(limb, At(-0.1, 0, 0.85)), Body(limb, At(-0.1, 0, 0.55)), Body(limb, At(0.1, 0, 0.85)), Body(limb, At(0.1, 0, 0.55)),
        ];
        RigidJoint[] joints =
        [
            new(JointKind.Ball, 1, 2, new(0, 0, 1.4), Vector3D.UnitZ) { Range = (0, 0.6), Damping = 0.2 },
            new(JointKind.Ball, 1, 3, new(-0.1, 0, 1.0), -Vector3D.UnitZ) { Range = (0, 1.2), Damping = 0.2 }, new(JointKind.Hinge, 3, 4, new(-0.1, 0, 0.7), Vector3D.UnitX) { Range = (-2.4, 0), Damping = 0.2 },
            new(JointKind.Ball, 1, 5, new(0.1, 0, 1.0), -Vector3D.UnitZ) { Range = (0, 1.2), Damping = 0.2 }, new(JointKind.Hinge, 5, 6, new(0.1, 0, 0.7), Vector3D.UnitX) { Range = (-2.4, 0), Damping = 0.2 },
        ];
        bodies[1] = Body(SolidShape.Box(new(0.15, 0.08, 0.2)), At(0, 0, 1.2), new(0.4, 0.8, 0));
        using var s = Solver(down, bodies, joints);
        var (energy, start) = (Energy(s), Sum(s));
        for (var i = 0; i < 720; i++)
        {
            s.Run(1.0 / 240);
            Assert.All(joints, j => Assert.InRange(Gap(s, j), 0, 1e-8));
        }
        Assert.All(Enumerable.Range(1, 6), b => Assert.InRange(s.Bounds(b).Center.Z, 0.04, 0.4));
        Assert.All(Enumerable.Range(1, 6), b => Assert.InRange(s.Speed(b).Velocity.Length, 0, 0.05));
        Assert.InRange((Energy(s) - energy) / s.Heat, -0.02, 0.02);
        Assert.InRange(Drift(s, start).Momentum, 0, 1e-6);
    }
}
