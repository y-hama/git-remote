using System.Numerics;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>同じ世界をたくさん同時に動かす計算（docs/plan/M2.md の T29）。理論の値と、1つの世界を解く RigidSolver の両方と比べる。</summary>
public sealed class RigidBatchTests : IDisposable
{
    private const double g = 9.80665, step = 1 / 240.0;

    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    // ---- シーンの部品 ----

    private static ContinuumBody Body(SolidShape shape, Pose pose, double friction = 0.5, double restitution = 1, Vector3D velocity = default, Vector3D spin = default, bool still = false)
    {
        var reach = Vector3D.One * shape.Radius;
        return new(Scenarios.Steel, p => shape.Look(pose.Inverse().Transform(p)).Distance < 0, pose.Position - reach, pose.Position + reach, p => velocity + Vector3D.Cross(spin, p - pose.Position))
        {
            Exact = (shape, pose), Fixed = still, Contact = new(friction, restitution),
        };
    }

    private static Pose At(double x, double y, double z, QuaternionD? turned = null) => new(new(x, y, z), turned ?? QuaternionD.Identity);
    /// <summary>上面が z = 0 の床。</summary>
    private static ContinuumBody Floor(double friction, double restitution = 1) => Body(SolidShape.Box(new(20, 20, 0.5)), At(0, 0, -0.5), friction, restitution, still: true);
    /// <summary>床ではなく重力の向きを傾け、斜面を表す。</summary>
    private static Vector3D Slope(double degrees) => new(g * Math.Sin(degrees * Math.PI / 180), 0, -g * Math.Cos(degrees * Math.PI / 180));
    private static readonly Vector3D down = new(0, 0, -g);

    private static readonly SolidShape rod = SolidShape.Box(new(0.25, 0.02, 0.02)), brick = SolidShape.Box(new(0.2, 0.05, 0.08)), wheel = SolidShape.Cylinder(0.1, 0.02);
    /// <summary>端の軸で吊った棒の、軸のまわりの慣性モーメント。</summary>
    private static double Swing => rod.Volume * Scenarios.Steel.Density * ((0.5 * 0.5 + 0.04 * 0.04) / 12 + 0.25 * 0.25);
    private static double Weight => rod.Volume * Scenarios.Steel.Density * g;

    private RigidBatch<float, Fp32> Single(Vector3D gravity, ContinuumBody[] bodies, params RigidJoint[] joints) => new(Accelerator, 2, bodies, gravity: gravity, joints: joints);

    /// <summary>進めた後に、2つの世界が同じであることと、エネルギーの収支（G-7）を確かめる。</summary>
    private static void Run<T, TReal>(RigidBatch<T, TReal> s, double time, double scale = double.PositiveInfinity) where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
    {
        var before = s.Totals(1).Energy + s.Heat(1) - s.Work(1);
        for (var i = 0; i < Math.Round(time / step); i++)
            s.Step(step);
        Assert.Equal(BatchFailure.None, s.Failure(1));
        Assert.Equal(s.Placement(0, 0), s.Placement(1, 0));
        Assert.Equal(time, s.Time(1), 1e-5);
        Assert.InRange((s.Totals(1).Energy + s.Heat(1) - s.Work(1) - before) / scale, -0.005, 0.005);
    }

    private static void Close(double expected, double actual, double ratio) => Assert.InRange(actual, expected - Math.Abs(expected) * ratio, expected + Math.Abs(expected) * ratio);

    // ---- 電荷 ----

    private static ContinuumBody Charged(Pose pose, double charge, bool still = false) => Body(SolidShape.Sphere(0.1), pose, still: still) with { Charge = charge };

    /// <summary>逆の電荷の2つの球は、クーロンの法則どおりの加速度で引き合い、全体の運動量は変わらない。</summary>
    [Fact]
    public void Opposite_charges_attract_by_coulombs_law()
    {
        using var s = Single(default, [Charged(At(0, 0, 0), 1e-5), Charged(At(2, 0, 0), -1e-5)]);
        const double time = 0.05;
        for (var i = 0; i < Math.Round(time / step); i++)
            s.Step(step);
        var mass = SolidShape.Sphere(0.1).Volume * Scenarios.Steel.Density;
        var speed = 8.9875517923e9 * 1e-10 / (2 * 2) / mass * time;
        Close(speed, s.Speed(1, 0).Velocity.X, 0.005);
        Close(-speed, s.Speed(1, 1).Velocity.X, 0.005);
    }

    /// <summary>動かない電荷と同じ符号の球は、離れる向きに動く。</summary>
    [Fact]
    public void Fixed_charge_pushes_the_same_sign_away()
    {
        using var s = Single(default, [Charged(At(0, 0, 0), 1e-5, still: true), Charged(At(0, 2, 0), 1e-5)]);
        for (var i = 0; i < 12; i++)
            s.Step(step);
        var mass = SolidShape.Sphere(0.1).Volume * Scenarios.Steel.Density;
        Close(8.9875517923e9 * 1e-10 / 4 / mass * 12 * step, s.Speed(1, 1).Velocity.Y, 0.005);
    }

    // ---- 理論の値（FP32） ----

    [Fact]
    public void Free_fall_follows_the_parabola()
    {
        using var s = Single(down, [Body(SolidShape.Sphere(0.1), At(0, 0, 100), velocity: new(3, 0, 5))]);
        Run(s, 2, 1e5);
        Close(6, s.Placement(1, 0).Position.X, 1e-5);
        Close(10 - g * 2, s.Placement(1, 0).Position.Z, 1e-5);
    }

    [Fact]
    public void Box_slides_down_a_slope_with_coulomb_friction()
    {
        using var s = Single(Slope(30), [Floor(0.3), Body(brick, At(0, 0, 0.08), 0.3)]);
        Run(s, 1, 100);
        Close(g * (0.5 - 0.3 * Math.Cos(Math.PI / 6)), s.Speed(1, 1).Velocity.X, 0.005);
    }

    /// <summary>滑り出す角度は、摩擦係数の逆正接（21.80°）である。</summary>
    [Theory]
    [InlineData(21.3, false)]
    [InlineData(22.3, true)]
    public void Box_starts_to_slide_at_the_friction_angle(double degrees, bool slides)
    {
        using var s = Single(Slope(degrees), [Floor(0.4), Body(brick, At(0, 0, 0.08), 0.4)]);
        Run(s, 1);
        var moved = s.Placement(1, 1).Position.X;
        Assert.True(slides ? moved > 0.02 : Math.Abs(moved) < 1e-5, $"{moved}");
    }

    [Fact]
    public void Ball_and_cylinder_roll_down_a_slope()
    {
        using var ball = Single(Slope(20), [Floor(0.5), Body(SolidShape.Sphere(0.1), At(0, 0, 0.1))]);
        using var roller = Single(Slope(20), [Floor(0.5), Body(SolidShape.Cylinder(0.1, 0.2), At(0, 0, 0.1, QuaternionD.FromEuler(new(Math.PI / 2, 0, 0))))]);
        Run(ball, 1, 90);
        Run(roller, 1, 200);
        Close(5.0 / 7 * g * Math.Sin(Math.PI / 9), ball.Speed(1, 1).Velocity.X, 0.005);
        Close(2.0 / 3 * g * Math.Sin(Math.PI / 9), roller.Speed(1, 1).Velocity.X, 0.005);
    }

    [Fact]
    public void Oblique_impact_with_friction_and_restitution()
    {
        const double mu = 0.1, e = 0.7, r = 0.1;
        using var s = Single(default, [Floor(mu, e), Body(SolidShape.Sphere(r), At(0, 0, 0.2), mu, e, new(2, 0, -3))]);
        Run(s, 0.1, 200);
        var (velocity, spin) = s.Speed(1, 1);
        Close(2 - mu * (1 + e) * 3, velocity.X, 0.005);
        Close(3 * e, velocity.Z, 0.005);
        Close(5 * mu * (1 + e) * 3 / (2 * r), spin.Y, 0.005);
    }

    [Fact]
    public void Stack_of_ten_boxes_stays_for_ten_seconds()
    {
        using var s = Single(down, [Floor(0.5, 0.5), .. Enumerable.Range(0, 10).Select(i => Body(SolidShape.Box(Vector3D.One * 0.05), At(0.01 * (i % 3 - 1), 0, 0.05 * (2 * i + 1)), 0.5, 0.5))]);
        Run(s, 10, 100);
        for (var i = 1; i <= 10; i++)
            Assert.InRange(s.Placement(1, i).Position.Length, 0, 1e-4);
    }

    /// <summary>倒れ始めるのは、重心が支える面の端を越える傾き（18.43°）から。</summary>
    [Theory]
    [InlineData(-0.5, false)]
    [InlineData(0.5, true)]
    public void Tall_box_tips_when_its_center_passes_the_edge(double beyond, bool tips)
    {
        using var s = Single(Slope(Math.Atan(1 / 3.0) * 180 / Math.PI + beyond), [Floor(1, 0.5), Body(SolidShape.Box(new(0.05, 0.05, 0.15)), At(0, 0, 0.15), 1, 0.5)]);
        Run(s, 3, 40);
        var up = s.Placement(1, 1).Rotation.Rotate(Vector3D.UnitZ).Z;
        Assert.True(tips ? up < 0.1 : up > 0.9999, $"{up}");
    }

    /// <summary>振れ幅 60° の周期。算術幾何平均で求めた楕円積分の解と比べる。</summary>
    [Fact]
    public void Pendulum_keeps_the_period_of_a_large_swing()
    {
        const double reach = Math.PI / 3;
        var start = QuaternionD.FromEuler(new(0, Math.PI / 2 - reach, 0));
        using var s = Single(down, [Body(rod, new(start.Rotate(new(0.25, 0, 0)), start))], new RigidJoint(JointKind.Hinge, -1, 0, default, Vector3D.UnitY));
        var (a, b) = (1.0, Math.Cos(reach / 2));
        while (a - b > 1e-14)
            (a, b) = ((a + b) / 2, Math.Sqrt(a * b));
        var period = 2 * Math.PI / a * Math.Sqrt(Swing / (Weight * 0.25));
        // 真下を通る時刻を数える。
        var crossed = new List<double>();
        var last = double.NaN;
        for (var i = 1; crossed.Count < 9; i++)
        {
            s.Step(step);
            var x = s.Placement(1, 0).Rotation.Rotate(start.Rotate(Vector3D.UnitX)).X;
            if (last * x < 0)
                crossed.Add((i - 1 + last / (last - x)) * step);
            last = x;
        }
        Close(period, (crossed[8] - crossed[0]) / 4, 0.001);
    }

    [Fact]
    public void Chain_of_ball_joints_keeps_momentum_and_stays_connected()
    {
        using var s = Single(default, [.. Enumerable.Range(0, 5).Select(i => Body(brick, At(0.4 * i, 0, 0), velocity: new(0, i % 2, 0.3 * i), spin: i == 2 ? new(5, 1, 2) : default))],
            [.. Enumerable.Range(0, 4).Select(i => new RigidJoint(JointKind.Ball, i, i + 1, new(0.4 * i + 0.2, 0, 0), Vector3D.UnitX))]);
        var before = s.Totals(1);
        Run(s, 2);
        var after = s.Totals(1);
        Assert.InRange((after.Momentum - before.Momentum).Length / before.Momentum.Length, 0, 1e-5);
        Assert.InRange((after.AngularMomentum - before.AngularMomentum).Length / before.AngularMomentum.Length, 0, 1e-5);
        for (var i = 0; i < 4; i++)
        {
            var pin = new Vector3D(0.4 * i + 0.2, 0, 0);
            Assert.InRange((s.Placement(1, i).Transform(pin) - s.Placement(1, i + 1).Transform(pin)).Length, 0, 2e-6);
        }
    }

    [Fact]
    public void Motor_brake_and_range_match_the_equations()
    {
        var inertia = wheel.Volume * Scenarios.Steel.Density * 0.1 * 0.1 / 2;
        using var turning = Single(default, [Body(wheel, At(0, 0, 0))], new RigidJoint(JointKind.Hinge, -1, 0, default, Vector3D.UnitZ) { Motor = new JointMotor.Turning(20, 0.2) });
        using var braking = Single(default, [Body(wheel, At(0, 0, 0), spin: new(0, 0, 20))], new RigidJoint(JointKind.Hinge, -1, 0, default, Vector3D.UnitZ) { Brake = 0.2 });
        using var ending = Single(down, [Body(brick, At(0, 0, 0))], new RigidJoint(JointKind.Slide, -1, 0, default, new(1, 0, 1)) { Range = (-0.5, 0.5) });
        Run(turning, 0.5, inertia * 20 * 20);
        Run(braking, 0.5, inertia * 20 * 20);
        Run(ending, 1, 200);
        Close(0.2 * 0.5 / inertia, turning.Speed(1, 0).Angular.Z, 0.001);
        Close(20 - 0.2 * 0.5 / inertia, braking.Speed(1, 0).Angular.Z, 0.001);
        Assert.Equal(-0.5, ending.JointAt(1, 0).Value, 1e-5);
        Assert.InRange(ending.Speed(1, 0).Velocity.Length, 0, 1e-5);
    }

    /// <summary>角度を保つモーターの力は、棒の重さによるトルクと釣り合う。力が足りないと、範囲の端まで下がる。</summary>
    [Theory]
    [InlineData(200, -0.7)]
    [InlineData(5, 1)]
    public void Placing_motor_holds_the_rod_only_when_it_is_strong_enough(double most, double angle)
    {
        using var s = Single(down, [Body(rod, At(0.25, 0, 0))], new RigidJoint(JointKind.Hinge, -1, 0, default, Vector3D.UnitY) { Motor = new JointMotor.Placing(-0.7, 3, most), Range = (-1, 1) });
        Run(s, 3, 20);
        var joint = s.JointAt(1, 0);
        Assert.Equal(angle, joint.Value, 1e-4);
        Close(most > 100 ? -Weight * 0.25 * Math.Cos(0.7) : -5, joint.Effort, 0.001);
    }

    // ---- 1つの世界を解く計算との一致（FP64） ----

    private static readonly RigidJoint[] twoHinges = [new(JointKind.Hinge, -1, 0, default, Vector3D.UnitY), new(JointKind.Hinge, 0, 1, new(0.5, 0, 0), Vector3D.UnitY)];

    public static TheoryData<string> Scenes => [.. scenes.Keys];
    private static readonly Dictionary<string, (Vector3D Gravity, ContinuumBody[] Bodies, RigidJoint[] Joints, double Time)> scenes = new()
    {
        ["滑る箱"] = (Slope(30), [Floor(0.3), Body(brick, At(0, 0, 0.08), 0.3)], [], 1),
        ["弾む球"] = (down, [Floor(0.3, 0.8), Body(SolidShape.Sphere(0.05), At(0, 0, 1.05), 0.3, 0.8, spin: new(0, 9, 0))], [], 2),
        ["円柱の衝突"] = (down, [Floor(0.4, 0.5), Body(SolidShape.Cylinder(0.05, 0.08), At(0, 0, 0.4, QuaternionD.FromEuler(new(0.4, 0.3, 0))), 0.4, 0.5)], [], 0.35),
        ["円錐の衝突"] = (down, [Floor(0.4, 0.5), Body(SolidShape.Cone(0.08, 0.08), At(0, 0, 0.4, QuaternionD.FromEuler(new(0.4, 0.3, 0))), 0.4, 0.5)], [], 0.35),
        ["輪の衝突"] = (down, [Floor(0.4, 0.5), Body(SolidShape.Torus(0.08, 0.03), At(0, 0, 0.4, QuaternionD.FromEuler(new(0.4, 0.3, 0))), 0.4, 0.5)], [], 0.35),
        ["二重振り子"] = (down, [Body(rod, At(0.25, 0, 0)), Body(rod, At(0.75, 0, 0))], twoHinges, 2),
        ["円すい形の範囲"] = (down, [Body(rod, At(0.25, 0, 0), spin: new(0, 0, 3))], [new(JointKind.Ball, -1, 0, default, Vector3D.UnitX) { Range = (0, 0.6), Damping = 0.05 }], 0.5),
        ["往復するモーター"] = (down, [Body(rod, At(0.25, 0, 0))], [new(JointKind.Hinge, -1, 0, default, Vector3D.UnitY) { Motor = new JointMotor.Swinging(0, 0.5, 1, 0.3, false, 20, 500) }], 2),
        ["腕で箱を押す"] = (down, [Floor(0.3, 0.3), Body(rod, At(0.25, 0, 0.3)), Body(SolidShape.Box(Vector3D.One * 0.1), At(0.35, 0.3, 0.1), 0.3, 0.3)], [new(JointKind.Hinge, -1, 1, new(0, 0, 0.3), Vector3D.UnitZ) { Motor = new JointMotor.Turning(2, 50) }], 1),
    };

    [Theory]
    [MemberData(nameof(Scenes))]
    public void Matches_the_solver_for_one_world(string name)
    {
        var (gravity, bodies, joints, time) = scenes[name];
        // 画面の計算。関節のあるシーンは、画面も同じ解き方を使う（ScreenBatch）。
        using IRigidMotion one = joints.Length > 0 ? new ScreenBatch(bodies, [.. bodies.Select((_, i) => i)], gravity, joints)
            : new RigidSolver(bodies, [.. bodies.Select(_ => 0.01)], gravity: gravity, joints: joints);
        using var many = new RigidBatch<double, Fp64>(Accelerator, 2, bodies, gravity: gravity, joints: joints);
        // GPU と同じ、世界の順に混ぜたデータの並べ方でも、答えは変わらない。
        using var mixed = new RigidBatch<double, Fp64>(Accelerator, 2, bodies, gravity: gravity, joints: joints, kernel: true);
        for (var i = 0; i < Math.Round(time / step); i++)
        {
            one.Run(step);
            many.Step(step);
            mixed.Step(step);
        }
        mixed.Wait();
        // 斜めの円の縁は、最も低い点を探す計算の細かさ（約 10⁻⁵ rad）だけ、触れる点がずれ、
        // 衝突の後の回転がその数倍まで変わる。
        var search = name is "円柱の衝突" or "円錐の衝突" ? 1e-4 : 0;
        for (var b = 0; b < bodies.Length; b++)
        {
            var (velocity, angular) = one.Speed(b);
            Assert.InRange((one.Placement(b).Position - many.Placement(1, b).Position).Length, 0, search > 0 ? 1e-5 : 1e-6);
            Assert.InRange((velocity - many.Speed(1, b).Velocity).Length, 0, 1e-6 + search * velocity.Length);
            Assert.InRange((angular - many.Speed(1, b).Angular).Length, 0, 1e-5 + search * angular.Length);
            Assert.Equal(many.Placement(1, b), mixed.Placement(1, b));
        }
        Assert.Equal(one.Heat, many.Heat(1), 1e-4);
        Assert.Equal(one.Work, many.Work(1), 1e-4);
    }

    /// <summary>関節を力積で解く RigidSolver と、角度そのもので解くこの計算は、解き方が別でも、刻みを細かくすると同じ答えに近づく。</summary>
    [Theory]
    [InlineData("二重振り子")]
    [InlineData("円すい形の範囲")]
    [InlineData("往復するモーター")]
    [InlineData("腕で箱を押す")]
    public void Both_ways_to_solve_joints_agree_as_the_step_shrinks(string name)
    {
        var (gravity, bodies, joints, time) = scenes[name];
        double Apart(double dt)
        {
            using var one = new RigidSolver(bodies, [.. bodies.Select(_ => 0.01)], gravity: gravity, joints: joints);
            using var many = new RigidBatch<double, Fp64>(Accelerator, 1, bodies, gravity: gravity, joints: joints);
            for (var i = 0; i < Math.Round(time / dt); i++)
            {
                one.Run(dt);
                many.Step(dt);
            }
            return Enumerable.Range(0, bodies.Length).Max(b => (one.Speed(b).Velocity - many.Speed(0, b).Velocity).Length);
        }
        var (usual, fine) = (Apart(step), Apart(step / 16));
        Assert.True(fine < usual / 4, $"{usual} → {fine}");
    }

    /// <summary>10段の積み上げと、軽い箱2つに1000倍重い箱を積んだ山は、解き残しを作らず、画面（倍精度）でも静止する。</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Tall_stack_and_heavy_box_are_solved(bool heavy)
    {
        ContinuumBody Cube(double z, double side, double mass) => Body(SolidShape.Box(Vector3D.One * (side / 2)), At(0, 0, z), 0.5, 0) with { Material = Scenarios.Steel with { Density = mass / (side * side * side) } };
        ContinuumBody[] bodies = heavy
            ? [Floor(0.5, 0), Cube(0.05, 0.1, 0.1), Cube(0.15, 0.1, 0.1), Cube(0.3, 0.2, 100)]
            : [Floor(0.5, 0), .. Enumerable.Range(0, 10).Select(i => Body(SolidShape.Box(new(0.1, 0.1, 0.05)), At(0, 0, 0.05 + 0.1 * i), 0.5, 0))];
        using var screen = new ScreenBatch(bodies, [.. bodies.Select((_, i) => i)], down, []);
        for (var i = 0; i < Math.Round(2 / step); i++)
            screen.Run(step);
        Assert.Equal(0, screen.Unfinished.Unsettled);
        for (var b = 1; b < bodies.Length; b++)
            Assert.InRange(screen.Placement(b).Position.Length, 0, 1e-5);
    }

    /// <summary>
    /// 4本の脚で立つ台は、荷重の配分が力のつり合いだけでは決まらない。同じ材質の脚は同じ硬さなので、
    /// 台が剛体で脚がわずかに縮むと、脚の力は位置の1次式（平面）になる。
    /// </summary>
    [Theory]
    [InlineData(0.1, 0.05)]
    [InlineData(0.05, 0.03)]
    public void Four_legs_share_the_load_like_equal_springs(double x, double y)
    {
        ContinuumBody Part(Vector3D half, Vector3D center, double mass) =>
            Body(SolidShape.Box(half), At(center.X, center.Y, center.Z), 0.5, 0) with { Material = Scenarios.Steel with { Density = mass / (8 * half.X * half.Y * half.Z) } };
        List<ContinuumBody> bodies = [Floor(0.5, 0), Part(new(0.55, 0.35, 0.02), new(0, 0, 0.22), 4), Part(new(0.05, 0.05, 0.05), new(x * 3, y * 3, 0.29), 6)];
        foreach (var (sx, sy) in new[] { (-1, -1), (-1, 1), (1, -1), (1, 1) })
            bodies.Add(Part(new(0.01, 0.01, 0.1), new(0.5 * sx, 0.3 * sy, 0.1), 0.01));
        using var screen = new ScreenBatch(bodies, [0, .. bodies.Skip(1).Select(_ => 1)], down, []);
        for (var i = 0; i < Math.Round(1 / step); i++)
            screen.Run(step);

        var mass = 10.04;
        var (cx, cy) = (6 * x * 3 / mass, 6 * y * 3 / mass);
        var supports = screen.Supports();
        var sums = new Dictionary<(int, int), double>();
        // 腕は重心からなので、脚は符号で分けられる。
        foreach (var (arm, force) in supports)
        {
            var key = (Math.Sign(arm.X + cx), Math.Sign(arm.Y + cy));
            sums[key] = sums.GetValueOrDefault(key) + force;
        }
        Assert.Equal(4, sums.Count);
        foreach (var ((sx, sy), force) in sums)
        {
            // 脚は (±0.5, ±0.3)。脚の底の4点の広がりも含めて、平面に分かれる。
            var share = 0.25 * (1 + sx * cx * 0.5 / (0.25 + 1e-4) + sy * cy * 0.3 / (0.09 + 1e-4));
            Assert.InRange(force / (mass * -down.Z), share - 0.005, share + 0.005);
        }
    }

    /// <summary>
    /// 脚の材質が違うと、硬い脚が多く受ける。台が剛体で脚の底が面の硬さ E* に比例するばねなら、脚の力は E* × (位置の1次式) になる。
    /// </summary>
    [Fact]
    public void Harder_legs_carry_more_of_the_load()
    {
        ContinuumBody Part(Vector3D half, Vector3D center, double mass, ElasticMaterial material) =>
            Body(SolidShape.Box(half), At(center.X, center.Y, center.Z), 0.5, 0) with { Material = material with { Density = mass / (8 * half.X * half.Y * half.Z) } };
        var soft = Scenarios.Steel with { Young = Scenarios.Steel.Young / 3 };
        List<ContinuumBody> bodies = [Floor(0.5, 0), Part(new(0.55, 0.35, 0.02), new(0, 0, 0.22), 10, Scenarios.Steel)];
        (int X, int Y)[] legs = [(-1, -1), (-1, 1), (1, -1), (1, 1)];
        // 対角の2本（左手前と右奥）を柔らかくする。
        bodies.AddRange(legs.Select(l => Part(new(0.01, 0.01, 0.1), new(0.5 * l.X, 0.3 * l.Y, 0.1), 0.01, l.X == l.Y ? soft : Scenarios.Steel)));
        using var screen = new ScreenBatch(bodies, [0, .. bodies.Skip(1).Select(_ => 1)], down, []);
        for (var i = 0; i < Math.Round(1 / step); i++)
            screen.Run(step);

        var sums = screen.Supports().GroupBy(s => (Math.Sign(s.Arm.X), Math.Sign(s.Arm.Y))).ToDictionary(g => g.Key, g => g.Sum(s => s.Force));
        var total = 10.04 * -down.Z;
        // 床も鋼なので、脚と床の E* の比は (1/2) : (1/4) = 2 : 1。荷重は中央なので、硬い脚は 1/3 ずつ、柔らかい脚は 1/6 ずつ。
        foreach (var (x, y) in legs)
        {
            var share = x == y ? 1.0 / 6 : 1.0 / 3;
            Assert.InRange(sums[(x, y)] / total, share - 0.005, share + 0.005);
        }
    }

    /// <summary>
    /// 支点のある棒の先を打つと、支点が力積の一部を受ける。支点まわりの角運動量は打った分だけ増え、速さはすぐに支点まわりの回転になる。
    /// 弾性体などが関節のある物を押す時に、この入口を使う。
    /// </summary>
    [Fact]
    public void Impulse_on_a_pivoted_rod_turns_it_about_the_pivot()
    {
        ContinuumBody[] bodies = [Body(rod, At(0.25, 0, 0)) with { Pivot = Vector3D.Zero }];
        using var screen = new ScreenBatch(bodies, [0], Vector3D.Zero, []);
        var (at, impulse) = (new Vector3D(0.5, 0, 0), new Vector3D(0, 0.3, 0));
        screen.Push(0, impulse, at, Vector3D.Zero);

        var now = screen.Totals()[0];
        var turning = screen.Speed(0).Angular;
        Assert.InRange((now.AngularMomentum - Vector3D.Cross(at, impulse)).Length, 0, 1e-12);
        Assert.InRange((screen.VelocityAt(0, Vector3D.Zero)).Length, 0, 1e-12);
        Assert.InRange((screen.VelocityAt(0, at) - Vector3D.Cross(turning, at)).Length, 0, 1e-12);
        Assert.InRange((now.Momentum - impulse - screen.Outside.Momentum).Length, 0, 1e-12);
        // 打った後も、同じ回転で進む。
        screen.Run(step);
        Assert.InRange((screen.Speed(0).Angular - turning).Length, 0, 1e-6);
    }

    /// <summary>熱の計算に渡す発熱は、滑る時の摩擦でも、ぶつかる時の反発の損失でも、失われたエネルギーと合い、触れた所に出る。</summary>
    [Theory]
    [InlineData(2.0, 0.0, 1.0)]
    [InlineData(0.0, -2.0, 0.5)]
    public void Heat_at_contacts_equals_the_lost_energy(double along, double down, double restitution)
    {
        var floor = Floor(0.5, restitution);
        var box = Body(SolidShape.Box(new(0.1, 0.1, 0.1)), At(0, 0, 0.1001), restitution: restitution, velocity: new(along, 0, down));
        using var screen = new ScreenBatch([floor, box], [0, 1], new(0, 0, -9.81), [], heated: true);
        screen.Run(1);

        var warmed = screen.TakeHeat();
        Assert.InRange(screen.Heat, 1e-3, double.MaxValue);
        Assert.InRange(warmed.Sum(w => w.Heat) / screen.Heat, 1 - 1e-9, 1 + 1e-9);
        Assert.All(warmed, w =>
        {
            Assert.Equal(1, w.First + w.Second);
            Assert.InRange(w.Point.Z, -0.01, 0.01);
        });
        Assert.Empty(screen.TakeHeat());
    }

    /// <summary>水が関節のある物を押す時の応答（力積で速度がどれだけ変わるか）は、前の計算と同じになる。抵抗と、速さを保つモーターも入る。</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Response_of_jointed_bodies_to_impulses_matches_the_solver(bool powered)
    {
        ContinuumBody[] bodies = [Body(rod, At(0.25, 0, 0)), Body(rod, At(0.75, 0, 0)), Body(rod, At(1.25, 0, 0))];
        RigidJoint[] joints =
        [
            new(JointKind.Hinge, -1, 0, default, Vector3D.UnitY) { Motor = powered ? new JointMotor.Turning(0, 1000) : null },
            new(JointKind.Hinge, 0, 1, new(0.5, 0, 0), Vector3D.UnitZ) { Damping = 0.5 },
            new(JointKind.Ball, 1, 2, new(1, 0, 0), Vector3D.UnitX),
        ];
        using var screen = new ScreenBatch(bodies, [0, 1, 2], Vector3D.Zero, joints);
        using var solver = new RigidSolver(bodies, [0.05, 0.05, 0.05], [0, 1, 2], Vector3D.Zero, joints: joints);
        Assert.True(screen.Linked);
        Vector3D[] impulses = [new(0.1, -0.2, 0.3), default, new(-0.3, 0.1, 0.2)], turns = [default, new(0.01, 0.02, -0.01), new(0.005, 0, 0.01)];
        var (velocity, angular, expected, turning) = (new Vector3D[3], new Vector3D[3], new Vector3D[3], new Vector3D[3]);
        screen.Respond([0, 1, 2], impulses, turns, velocity, angular, 1e-3);
        solver.Respond([0, 1, 2], impulses, turns, expected, turning, 1e-3);
        for (var i = 0; i < 3; i++)
        {
            Assert.InRange((velocity[i] - expected[i]).Length, 0, 1e-9 * (1 + expected[i].Length));
            Assert.InRange((angular[i] - turning[i]).Length, 0, 1e-9 * (1 + turning[i].Length));
        }
        // 応答を求めても、物は動かない。
        Assert.All(Enumerable.Range(0, 3), i => Assert.InRange(screen.Speed(i).Velocity.Length, 0, 1e-12));
        // 実際に力積を加えた時の変化も、応答と同じ。
        screen.Push(2, impulses[2], screen.Bounds(2).Center, turns[2]);
        screen.Respond([2], [impulses[2]], [turns[2]], velocity.AsSpan(0, 1), angular.AsSpan(0, 1), 1e-3);
        if (!powered)
            Assert.InRange((screen.Speed(2).Angular - angular[0]).Length, 0, 0.02 * (1 + angular[0].Length));
    }

    /// <summary>
    /// 面がほぼ平らに触れていて、離れながら回る箱の1つの角だけが床へ向かう。角を1点の衝突として解き、理論の速さになる
    /// （反発 1、摩擦なしでは、角の速さが逆向きになり、重心は力積 m/4 の分だけ速くなる）。
    /// </summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_single_corner_hitting_while_the_face_leaves_bounces_as_a_point(bool managed)
    {
        const double half = 0.1;
        ContinuumBody[] bodies = [Floor(0), Body(SolidShape.Box(Vector3D.One * half), At(0, 0, half), 0, 1, new(0, 0, 1.5), new(-10, 10, 0))];
        using IRigidMotion motion = managed ? new RigidSolver(bodies, [0.05, 0.05], [0, 1], Vector3D.Zero) : new ScreenBatch(bodies, [0, 1], Vector3D.Zero, []);
        var before = motion.Totals()[1].KineticEnergy;
        motion.Run(1e-4);

        Assert.InRange(motion.Speed(1).Velocity.Z, 1.75 - 0.01, 1.75 + 0.01);
        Assert.InRange(motion.Totals()[1].KineticEnergy / before, 0.99, 1.001);
        Assert.Equal(0, motion.Unfinished.Cut);
    }

    /// <summary>原点へ引くばね。離れた所からの力（磁石や気体など）の代わり。</summary>
    private sealed class Spring(Func<Vector3D> at, double stiffness) : IRemoteForces
    {
        public double LongestStep => 1e-3;
        public IReadOnlyList<(int Body, Vector3D Force, Vector3D At, Vector3D Moment)> Act(double time) => [(0, at() * -stiffness, at(), Vector3D.Zero)];
    }

    /// <summary>離れた所からの力は、進む前と後の平均で効くので、ばねの振動は理論の周期で戻り、振幅が保たれる。</summary>
    [Fact]
    public void Remote_spring_oscillates_with_the_theoretical_period()
    {
        ContinuumBody[] bodies = [Body(SolidShape.Sphere(0.1), At(0.5, 0, 0))];
        using var screen = new ScreenBatch(bodies, [0], Vector3D.Zero, []);
        var mass = screen.Member(0).Mass;
        var stiffness = mass * 4 * Math.PI * Math.PI;
        screen.Remote = new Spring(() => screen.Member(0).Center, stiffness);
        // 周期は1秒。
        screen.Run(0.25);
        Assert.InRange(screen.Member(0).Center.Length, 0, 1e-4);
        screen.Run(9.75);
        Assert.InRange((screen.Member(0).Center - new Vector3D(0.5, 0, 0)).Length, 0, 1e-3);
        Assert.InRange(screen.Speed(0).Velocity.Length, 0, 0.01);
    }

    /// <summary>支点のある振り子では、支点が受ける力を外との出入りに数えるので、運動量の変化と一致する。</summary>
    [Fact]
    public void Reaction_of_a_pivot_is_counted_as_an_outside_exchange()
    {
        ContinuumBody[] bodies = [Body(rod, At(0.25, 0, 0)) with { Pivot = Vector3D.Zero }];
        using var screen = new ScreenBatch(bodies, [0], down, []);
        var before = screen.Totals()[0].Momentum;
        for (var i = 0; i < Math.Round(0.5 / step); i++)
            screen.Run(step);
        var change = screen.Totals()[0].Momentum - before;
        Assert.True(change.Length > 0.1);
        Assert.InRange((change - screen.Outside.Momentum).Length / change.Length, 0, 1e-3);
    }

    // ---- 世界ごとの違い ----

    [Fact]
    public void Worlds_do_not_affect_each_other()
    {
        RigidJoint[] joints = [new(JointKind.Hinge, -1, 0, default, Vector3D.UnitZ) { Motor = new JointMotor.Turning(1, 1000) }];
        using var s = new RigidBatch<float, Fp32>(Accelerator, 3, [Body(wheel, At(0, 0, 0)), Body(SolidShape.Sphere(0.1), At(2, 0, 0))], joints: joints);
        s.SetMotor(1, 0, new JointMotor.Turning(5, 1000), 0);
        s.Move(2, 1, At(0, 0, 3), new(0, 1, 0), default);
        for (var i = 0; i < 240; i++)
            s.Step(step);
        Assert.Equal([1, 5, 1], Enumerable.Range(0, 3).Select(w => Math.Round(s.Speed(w, 0).Angular.Z, 4)));
        Assert.Equal(default, s.Placement(0, 1).Position);
        Assert.InRange((s.Placement(2, 1).Position - new Vector3D(0, 1, 3)).Length, 0, 1e-5);

        var others = (s.Placement(0, 0), s.Placement(2, 1));
        s.Reset(1);
        Assert.Equal(0, s.Time(1));
        Assert.Equal(Pose.Identity, s.Placement(1, 0));
        Assert.Equal(others, (s.Placement(0, 0), s.Placement(2, 1)));
        for (var i = 0; i < 240; i++)
            s.Step(step);
        // モーターの指示も、初めに戻る。
        Assert.Equal(1, s.Speed(1, 0).Angular.Z, 1e-4);
        Assert.Equal(1, s.Time(1), 1e-4);
        Assert.Equal(2, s.Time(0), 1e-4);
    }

    [Fact]
    public void World_that_runs_out_of_contacts_stops_and_says_so()
    {
        using var s = new RigidBatch<float, Fp32>(Accelerator, 2, [Floor(0.5), Body(brick, At(0, 0, 0.08)), Body(SolidShape.Sphere(0.1), At(1, 0, 5))], gravity: down, contacts: 3);
        // 片方だけ、箱を床から離しておく。
        s.Move(1, 1, At(0, 0, 50), default, default);
        for (var i = 0; i < 24; i++)
            s.Step(step);
        Assert.Equal((BatchFailure.TooManyContacts, BatchFailure.None), (s.Failure(0), s.Failure(1)));
        Assert.True(s.Time(0) < 0.01);
        Assert.Equal(0.1, s.Time(1), 1e-5);
    }

    [Fact]
    public void Refuses_what_it_cannot_solve_yet()
    {
        var box = Body(brick, At(0, 0, 0));
        Assert.Throws<BatchException>(() => Single(default, [box with { Exact = null }]));
        // 3つの物を輪につなぐ。
        ContinuumBody[] three = [box, Body(brick, At(1, 0, 0)), Body(brick, At(2, 0, 0))];
        Assert.Throws<BatchException>(() => Single(default, three, [.. new[] { (0, 1), (1, 2), (2, 0) }.Select(p => new RigidJoint(JointKind.Ball, p.Item1, p.Item2, default, Vector3D.UnitX))]));
    }

    // ---- デバイスのメモリの中だけでのやり取り（docs/plan/M10.md の L-1） ----

    /// <summary>行動、やり直し、姿勢の読み出しを、CPU から行った時と、GPU の中だけで行った時とで比べる。</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Exchange_on_the_device_equals_the_one_from_the_host(bool kernel)
    {
        ContinuumBody[] bodies = [Floor(0.5), Body(rod, At(0.25, 0, 1)), Body(rod, At(0.75, 0, 1)), Body(SolidShape.Sphere(0.1), At(2, 0, 0.5))];
        RigidJoint[] joints = [new(JointKind.Hinge, -1, 1, new(0, 0, 1), Vector3D.UnitY), new(JointKind.Hinge, 1, 2, new(0.5, 0, 1), Vector3D.UnitY)];
        RigidBatch<float, Fp32> New() => new(Accelerator, 3, bodies, gravity: down, joints: joints, kernel: kernel);
        using var host = New();
        using var device = New();
        var command = device.Commander([(0, JointControl.Angle, 4, 100), (1, JointControl.Torque, 0, 3)]);
        var write = device.PoseWriter([3, 1, 2]);
        using var goals = Accelerator.Allocate1D(Enumerable.Range(0, 3).SelectMany(w => new JointGoal[] { new() { Angle = 0.2f * w, Torque = 60 + 100 * w }, new() { Torque = 2 - 3 * w } }).ToArray());
        using var marked = Accelerator.Allocate1D(new[] { 0, 1, 0 });
        using var poses = Accelerator.Allocate1D<float>(3 * 3 * 7);
        void Command()
        {
            command(goals.View);
            for (var w = 0; w < 3; w++)
            {
                // 上限を超えた分は、切り捨てられる。
                host.SetMotor(w, 0, new JointMotor.Placing(0.2f * w, 4, Math.Min(100, 60 + 100 * w)), 0);
                host.SetMotor(w, 1, new JointMotor.Pushing(Math.Max(-3, 2 - 3 * w)), 0);
            }
        }
        void Steps()
        {
            for (var i = 0; i < 60; i++)
            {
                host.Step(step);
                device.Step(step);
            }
        }
        Command();
        Steps();
        device.Reset(marked.View);
        host.Reset(1);
        Steps();
        Command();
        Steps();
        write(poses.View);
        Accelerator.Synchronize();
        var read = poses.GetAsArray1D();
        for (var w = 0; w < 3; w++)
        {
            Assert.Equal(w == 1 ? 0.5 : 0.75, device.Time(w), 1e-6);
            for (var k = 0; k < 3; k++)
            {
                var b = new[] { 3, 1, 2 }[k];
                Assert.Equal(host.Placement(w, b), device.Placement(w, b));
                Assert.Equal(host.Speed(w, b), device.Speed(w, b));
                var at = read.AsSpan((w * 3 + k) * 7, 7);
                var pose = new Pose(new(at[0], at[1], at[2]), new QuaternionD(at[3], at[4], at[5], at[6]).Normalized());
                // 重心は、初めの重心を動かした所にある。
                Assert.InRange((device.Placement(w, b).Transform(device.Center(b)) - pose.Position).Length, 0, 1e-6);
                Assert.InRange((device.Placement(w, b).Rotation.Rotate(Vector3D.UnitX) - pose.Rotation.Rotate(Vector3D.UnitX)).Length, 0, 1e-6);
            }
        }
        // 手元から1つの世界の指示を変えても、GPU の中で決めたほかの世界の指示は残る。
        device.SetMotor(0, 0, null, 0);
        host.SetMotor(0, 0, null, 0);
        Steps();
        for (var w = 0; w < 3; w++)
            Assert.Equal(host.Placement(w, 2), device.Placement(w, 2));
    }

    /// <summary>GPU の中で書いた状態が、CPU で読んだ値と合う。動きを変えても、関節のつなぎ目は離れない。</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void States_and_changes_on_the_device_keep_the_joints(bool kernel)
    {
        ContinuumBody[] bodies = [Floor(0.5), Body(rod, At(0, 0, 1)), Body(rod, At(0.5, 0, 1)), Body(rod, At(1, 0, 1)), Body(SolidShape.Sphere(0.1), At(3, 0, 0.1))];
        // 3つ目のつなぎは、物の順を逆にして、角度の向きの扱いも確かめる。
        RigidJoint[] joints = [new(JointKind.Hinge, 1, 2, new(0.25, 0, 1), Vector3D.UnitY), new(JointKind.Hinge, 3, 2, new(0.75, 0, 1), Vector3D.UnitZ) { Range = (-0.4, 0.4) }];
        using var s = new RigidBatch<float, Fp32>(Accelerator, 2, bodies, gravity: down, joints: joints, kernel: kernel);
        var write = s.StateWriter([1, 2, 3, 4], [0, 1]);
        var change = s.Changer(1, [0, 1]);
        using var marked = Accelerator.Allocate1D(new[] { 0, 1 });
        float[] own = [0.5f, 1, 2, 3, 0.4f, 0.5f, 0.6f, 0, 0, 0, 0.7f, 0.9f];
        using var changes = Accelerator.Allocate1D((float[])[.. own, .. own]);
        using var states = Accelerator.Allocate1D<float>(2 * StateLayout.Size(4, 2));
        for (var i = 0; i < 30; i++)
            s.Step(step);
        double[] before = [s.JointAt(1, 0).Value, s.JointAt(1, 1).Value];
        var height = s.Placement(1, 1).Transform(s.Center(1)).Z;
        var speed = s.Speed(1, 1).Velocity;
        change(marked.View, changes.View);
        Assert.Equal(before[0], s.JointAt(0, 0).Value, 1e-6);
        Assert.Equal(before[0] + 0.7, s.JointAt(1, 0).Value, 1e-5);
        // 動ける範囲で止まる。
        Assert.Equal(0.4, s.JointAt(1, 1).Value, 1e-5);
        Assert.Equal(height + 0.5, s.Placement(1, 1).Transform(s.Center(1)).Z, 1e-5);
        Assert.InRange((s.Speed(1, 1).Velocity - speed - new Vector3D(1, 2, 3)).Length, 0, 1e-5);
        void Check()
        {
            write(states.View);
            Accelerator.Synchronize();
            var read = states.GetAsArray1D();
            for (var w = 0; w < 2; w++)
            {
                for (var k = 0; k < 4; k++)
                {
                    var at = w * StateLayout.Size(4, 2) + k * StateLayout.Body;
                    var (velocity, angular) = s.Speed(w, k + 1);
                    Vector3D V(int i) => new(read[at + i], read[at + i + 1], read[at + i + 2]);
                    Assert.InRange((V(0) - s.Placement(w, k + 1).Transform(s.Center(k + 1))).Length, 0, 1e-5);
                    Assert.InRange((V(StateLayout.Velocity) - velocity).Length, 0, 1e-4);
                    Assert.InRange((V(StateLayout.Angular) - angular).Length, 0, 1e-4);
                    // 床に置いた球は、重さの分だけ押される。
                    if (k == 3)
                        Close(SolidShape.Sphere(0.1).Volume * Scenarios.Steel.Density * g, read[at + StateLayout.Touch], 0.01);
                }
                for (var j = 0; j < 2; j++)
                {
                    var at = w * StateLayout.Size(4, 2) + 4 * StateLayout.Body + j * StateLayout.Joint;
                    var (a, b) = (joints[j].First, joints[j].Second);
                    var axis = s.Placement(w, a).Rotation.Rotate(joints[j].Axis);
                    Assert.Equal(s.JointAt(w, j).Value, read[at], 1e-6);
                    Assert.Equal(Vector3D.Dot(axis, s.Speed(w, b).Angular - s.Speed(w, a).Angular), read[at + StateLayout.Rate], 1e-4);
                    // つなぎ目の点は、どちらの物から見ても同じ所にある。
                    Assert.InRange((s.Placement(w, a).Transform(joints[j].Point) - s.Placement(w, b).Transform(joints[j].Point)).Length, 0, 1e-5);
                }
                Assert.Equal(0, read[(w + 1) * StateLayout.Size(4, 2) - 1]);
            }
        }
        Check();
        for (var i = 0; i < 5; i++)
            s.Step(step);
        Check();
    }

    // ---- 画面のシーン ----

    private static Scene Load(string name)
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(folder.FullName, "UniPhys.slnx")))
            folder = folder.Parent!;
        return SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", $"{name}.uniphys.json"), out _);
    }

    /// <summary>1つ目の世界には逆の操作を与えて、2つ目の世界を画面の計算と比べる。</summary>
    private void Compare(string name, Controls controls, Action<SceneWorld, SceneBatch, Scene> check)
    {
        var scene = Load(name);
        using var one = new SceneWorld(scene, Accelerator, _ => null);
        using var many = new SceneBatch(scene, Accelerator, _ => null, 2);
        many.Operate(0, new(-controls.Drive, -controls.Steer, 0));
        many.Operate(1, controls);
        one.Operate(controls);
        for (var i = 0; i < 240; i++)
        {
            one.Step();
            many.Step();
        }
        Assert.Equal(BatchFailure.None, many.Failure);
        check(one, many, scene);
    }

    [Theory]
    [InlineData("m2-car")]
    [InlineData("m2-mannequin")]
    public void Demo_moves_as_on_the_screen(string name) => Compare(name, new(1, 0, 0), (one, many, _) =>
    {
        var poses = one.Look().Poses;
        Assert.All(many.Poses(1), p => Assert.InRange((poses[p.Id].Position - p.Pose.Position).Length, 0, 1e-4));
    });

    /// <summary>曲がる時は、滑るかどうかの境目が丸めの誤差で少し動く。</summary>
    [Fact]
    public void Turning_car_follows_the_one_on_the_screen() => Compare("m2-car", new(1, 0.5, 0), (one, many, scene) =>
    {
        var body = scene.Nodes.Values.First(n => n.Name == "車体").Id;
        Vector3D Of(int world) => many.Poses(world).First(p => p.Id == body).Pose.Position;
        var (start, expected) = (scene.WorldPose(body).Position, one.Look().Poses[body].Position);
        Assert.True((expected - start).Length > 1);
        Assert.InRange((Of(1) - expected).Length / (expected - start).Length, 0, 0.01);
        // 逆の操作を与えた世界は、反対へ進む。
        Assert.True(Of(0).X < start.X - 0.5);
    });

    /// <summary>材質の組の摩擦は、画面の計算でも、学習で並べる計算でも同じ値を使う。</summary>
    [Fact]
    public void Pair_of_materials_slides_the_same_on_both()
    {
        var (floor, box) = (Guid.NewGuid(), Guid.NewGuid());
        SceneEdit Set(Guid id, string property, PropertyValue value) => new SceneEdit.SetProperty(id, TraitKeys.Dynamics, property, value);
        var angle = 30 * Math.PI / 180;
        var scene = SceneEditor.Apply(Scene.Create(), new SceneEdit.Batch(
        [
            new SceneEdit.SetGravity(new(9.80665 * Math.Sin(angle), 0, -9.80665 * Math.Cos(angle))),
            new SceneEdit.AddObject(floor, "床", null, [TraitKeys.Shape, TraitKeys.Dynamics]),
            new SceneEdit.AddObject(box, "箱", null, [TraitKeys.Shape, TraitKeys.Dynamics]),
            new SceneEdit.SetProperty(floor, TraitKeys.Shape, "kind", new PropertyValue.Text("box")),
            new SceneEdit.SetProperty(floor, TraitKeys.Shape, "size", new PropertyValue.Vector(new(20, 20, 0.5))),
            new SceneEdit.SetProperty(box, TraitKeys.Shape, "kind", new PropertyValue.Text("box")),
            new SceneEdit.SetProperty(box, TraitKeys.Shape, "size", new PropertyValue.Vector(new(0.2, 0.2, 0.1))),
            new SceneEdit.SetPose(floor, new(new(0, 0, -0.25), QuaternionD.Identity)),
            new SceneEdit.SetPose(box, new(new(0, 0, 0.05), QuaternionD.Identity)),
            Set(floor, "model", new PropertyValue.Text("fixed")),
            Set(floor, "material", new PropertyValue.Text("steel")),
            Set(box, "material", new PropertyValue.Text("ice")),
            new SceneEdit.SetFriction("steel", "ice", 0.02),
        ])).Scene;
        using var one = new SceneWorld(scene, Accelerator, _ => null);
        using var many = new SceneBatch(scene, Accelerator, _ => null, 1);
        for (var i = 0; i < 100; i++)
            one.Step();
        for (var i = 0; i < 100; i++)
            many.Step();
        // 摩擦係数 0.02 の斜面を滑る距離。物体の値（鋼 0.42 と氷 0.02 の相乗平均 0.09）なら、これより短い。
        var time = 100 * one.TimeStep;
        var expected = 9.80665 * (Math.Sin(angle) - 0.02 * Math.Cos(angle)) * time * time / 2;
        Assert.InRange(one.Look().Poses[box].Position.X, 0.98 * expected, 1.02 * expected);
        Assert.InRange(many.Poses(0).First(p => p.Id == box).Pose.Position.X, 0.98 * expected, 1.02 * expected);
    }

    [Theory]
    [InlineData("m2-rubber")]
    [InlineData("m2-planets")]
    [InlineData("m5-charges")]
    [InlineData("m4-gas")]
    public void Demo_with_other_physics_is_refused(string name) => Assert.Throws<BatchException>(() => new SceneBatch(Load(name), Accelerator, _ => null, 2));
}
