using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>重力、摩擦、反発のある剛体（docs/plan/M2.md の G-3〜G-7）。</summary>
public sealed class RigidContactTests
{
    private const double g = 9.80665;

    private static ContinuumBody Body(SolidShape shape, Pose pose, double friction, double restitution = 1, Vector3D velocity = default, Vector3D spin = default, bool still = false)
    {
        var reach = Vector3D.One * shape.Radius;
        return new(Scenarios.Steel, p => shape.Look(pose.Inverse().Transform(p)).Distance < 0, pose.Position - reach, pose.Position + reach, p => velocity + Vector3D.Cross(spin, p - pose.Position))
        {
            Exact = (shape, pose), Fixed = still, Contact = new(friction, restitution),
        };
    }

    /// <summary>上面が z = 0 の床。</summary>
    private static ContinuumBody Floor(double friction, double restitution = 1) =>
        Body(SolidShape.Box(new(20, 20, 0.5)), new(new(0, 0, -0.5), QuaternionD.Identity), friction, restitution, still: true);

    private static RigidSolver Solver(Vector3D gravity, params ContinuumBody[] bodies) => new(bodies, [.. bodies.Select(_ => 0.01)], gravity: gravity);

    /// <summary>床ではなく重力の向きを傾け、斜面を表す。</summary>
    private static Vector3D Slope(double degrees) => new(g * Math.Sin(degrees * Math.PI / 180), 0, -g * Math.Cos(degrees * Math.PI / 180));

    private static void Close(double expected, double actual, double ratio) => Assert.InRange(actual, expected - Math.Abs(expected) * ratio, expected + Math.Abs(expected) * ratio);

    private static double Energy(RigidSolver s) => s.Totals().Sum(t => t.Energy) + s.Heat;

    private static void Balanced(RigidSolver s, double before, double scale) => Assert.InRange((Energy(s) - before) / scale, -0.005, 0.005);

    [Fact]
    public void Free_fall_is_exact()
    {
        using var s = Solver(new(0, 0, -g), Body(SolidShape.Sphere(0.1), new(new(0, 0, 100), QuaternionD.Identity), 0, velocity: new(3, 0, 5)));
        s.Run(2);
        var p = s.Placement(0).Transform(new(0, 0, 100));
        Assert.Equal(6, p.X, 1e-9);
        Assert.Equal(100 + 10 - g * 2, p.Z, 1e-9);
    }

    /// <summary>輪の中で傾いた円柱は、どこも重なっていなければ、押し戻されない。円柱の側面を軸の線で表すため、外に出た点を接触にしないことを確かめる。</summary>
    [Fact]
    public void Tilted_cylinder_inside_a_ring_is_not_pushed_while_clear()
    {
        const double tilt = -0.3864;
        var pose = new Pose(new(0.001747, 0, 0.006327), new(0, Math.Sin(tilt / 2), 0, Math.Cos(tilt / 2)));
        using var s = Solver(Vector3D.Zero, Body(SolidShape.Torus(0.009, 0.0025), new(Vector3D.Zero, QuaternionD.Identity), 0, still: true), Body(SolidShape.Cylinder(0.005, 0.005), pose, 0));
        s.Run(0.02);
        var moved = s.Placement(1).Transform(pose.Position);
        Assert.InRange((moved - pose.Position).Length, 0, 1e-12);
        Assert.InRange(s.Speed(1).Angular.Length, 0, 1e-12);
    }

    /// <summary>粗い格子で表したメッシュの物体も、三角形の面で床に触れ、浮かずに静止する。</summary>
    [Fact]
    public void Mesh_box_rests_on_the_floor_at_its_faces()
    {
        var half = new Vector3D(0.3, 0.2, 0.25);
        Vector3D Corner(int i) => new((i & 1) == 0 ? -half.X : half.X, (i & 2) == 0 ? -half.Y : half.Y, (i & 4) == 0 ? 0 : 2 * half.Z);
        (int, int, int)[] triangles = [(0, 2, 1), (1, 2, 3), (4, 5, 6), (5, 7, 6), (0, 1, 4), (1, 5, 4), (2, 6, 3), (3, 6, 7), (0, 4, 2), (2, 4, 6), (1, 3, 5), (3, 7, 5)];
        var faces = new NearestSurface(new Mesh([.. Enumerable.Range(0, 8).Select(Corner)], triangles));
        var body = new ContinuumBody(Scenarios.Steel, faces.Contains, Corner(0), Corner(7), _ => Vector3D.Zero) { Faces = faces, Contact = new(0.5, 0) };
        using var s = new RigidSolver([Floor(0.5, 0), body], [0.07, 0.07], gravity: new(0, 0, -g));
        Assert.InRange(s.Placement(1).Transform(Vector3D.Zero).Length, 0, 1e-5);
        Assert.InRange(s.Speed(1).Velocity.Length, 0, 1e-6);
        Assert.InRange(s.Speed(1).Angular.Length, 0, 1e-6);
    }

    [Fact]
    public void Box_slides_down_a_slope_with_coulomb_friction()
    {
        const double angle = 30, mu = 0.3;
        using var s = Solver(Slope(angle), Floor(mu), Body(SolidShape.Box(new(0.1, 0.1, 0.05)), new(new(0, 0, 0.05), QuaternionD.Identity), mu));
        var before = Energy(s);
        s.Run(1);
        var a = g * (Math.Sin(angle * Math.PI / 180) - mu * Math.Cos(angle * Math.PI / 180));
        Close(a, s.Speed(1).Velocity.X, 0.005);
        Close(a / 2, s.Placement(1).Position.X, 0.005);
        Assert.True(s.Heat > 0);
        Balanced(s, before, s.Totals()[1].KineticEnergy);
    }

    /// <summary>材質の組に値があれば、物体の摩擦係数ではなく、その値で滑る。</summary>
    [Fact]
    public void Pair_of_materials_decides_the_friction()
    {
        const double angle = 30, mu = 0.02;
        var pairs = new Dictionary<(string, string), double> { [("ice", "steel")] = mu };
        var floor = Floor(0.5);
        var box = Body(SolidShape.Box(new(0.1, 0.1, 0.05)), new(new(0, 0, 0.05), QuaternionD.Identity), 0.5);
        floor = floor with { Contact = floor.Contact with { Material = "steel", Pairs = pairs } };
        using var s = Solver(Slope(angle), floor, box with { Contact = box.Contact with { Material = "ice", Pairs = pairs } });
        s.Run(1);
        Close(g * (Math.Sin(angle * Math.PI / 180) - mu * Math.Cos(angle * Math.PI / 180)), s.Speed(1).Velocity.X, 0.005);
    }

    /// <summary>止まっている物は静止摩擦の角度まで動かず、滑り出した物は滑る時の摩擦で減速する。</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Static_friction_holds_a_resting_box_but_not_a_moving_one(bool moving)
    {
        const double angle = 20, sliding = 0.2, still = 0.6;
        var floor = Floor(sliding);
        var box = Body(SolidShape.Box(new(0.1, 0.1, 0.05)), new(new(0, 0, 0.05), QuaternionD.Identity), sliding, velocity: moving ? new(1, 0, 0) : default);
        using var s = Solver(Slope(angle), floor with { Contact = floor.Contact with { Static = still } }, box with { Contact = box.Contact with { Static = still } });
        s.Run(1);
        var a = g * (Math.Sin(angle * Math.PI / 180) - sliding * Math.Cos(angle * Math.PI / 180));
        if (moving) Close(1 + a, s.Speed(1).Velocity.X, 0.005);
        else Assert.InRange(s.Placement(1).Position.X, -1e-5, 1e-5);
    }

    /// <summary>静止摩擦の角度を超えると滑り出し、その後は滑る時の摩擦で加速する。</summary>
    [Fact]
    public void Box_beyond_the_static_angle_slides_with_the_sliding_coefficient()
    {
        const double angle = 35, sliding = 0.2, still = 0.6;
        var floor = Floor(sliding);
        var box = Body(SolidShape.Box(new(0.1, 0.1, 0.05)), new(new(0, 0, 0.05), QuaternionD.Identity), sliding);
        using var s = Solver(Slope(angle), floor with { Contact = floor.Contact with { Static = still } }, box with { Contact = box.Contact with { Static = still } });
        s.Run(1);
        Close(g * (Math.Sin(angle * Math.PI / 180) - sliding * Math.Cos(angle * Math.PI / 180)), s.Speed(1).Velocity.X, 0.03);
    }

    /// <summary>滑り出す角度は、摩擦係数の逆正接である。</summary>
    [Theory]
    [InlineData(-0.5, false)]
    [InlineData(0.5, true)]
    public void Box_starts_to_slide_at_the_friction_angle(double more, bool slides)
    {
        const double mu = 0.4;
        using var s = Solver(Slope(Math.Atan(mu) * 180 / Math.PI + more), Floor(mu), Body(SolidShape.Box(new(0.1, 0.1, 0.05)), new(new(0, 0, 0.05), QuaternionD.Identity), mu));
        s.Run(1);
        if (slides) Assert.True(s.Placement(1).Position.X > 0.02);
        else Assert.InRange(s.Placement(1).Position.X, -1e-5, 1e-5);
    }

    [Theory]
    [InlineData(false, 5.0 / 7)]
    [InlineData(true, 2.0 / 3)]
    public void Ball_and_cylinder_roll_down_a_slope(bool cylinder, double share)
    {
        const double angle = 20;
        var turn = QuaternionD.FromEuler(new(Math.PI / 2, 0, 0));
        using var s = Solver(Slope(angle), Floor(0.5), Body(cylinder ? SolidShape.Cylinder(0.1, 0.2) : SolidShape.Sphere(0.1), new(new(0, 0, 0.1), turn), 0.5));
        var before = Energy(s);
        s.Run(1);
        var v = share * g * Math.Sin(angle * Math.PI / 180);
        Close(v, s.Speed(1).Velocity.X, 0.005);
        Close(v / 0.1, s.Speed(1).Angular.Y, 0.005);
        Balanced(s, before, s.Totals()[1].KineticEnergy);
    }

    /// <summary>滑っている球は、摩擦で回り始め、初めの速さの 5/7 で転がる。</summary>
    [Fact]
    public void Sliding_ball_starts_to_roll()
    {
        using var s = Solver(new(0, 0, -g), Floor(0.2), Body(SolidShape.Sphere(0.1), new(new(0, 0, 0.1), QuaternionD.Identity), 0.2, velocity: new(2, 0, 0)));
        var before = Energy(s);
        // 転がり始める時刻は 2v/(7μg) = 0.29 秒。
        s.Run(0.5);
        Close(10.0 / 7, s.Speed(1).Velocity.X, 0.005);
        Close(100.0 / 7, s.Speed(1).Angular.Y, 0.005);
        Close(0.5 * s.Totals()[1].Mass * 4 * 2 / 7, s.Heat, 0.005);
        Balanced(s, before, s.Heat);
    }

    /// <summary>床に斜めに当たる球。摩擦が小さければ滑ったまま、大きければ滑りが止まる。</summary>
    [Theory]
    [InlineData(0.1)]
    [InlineData(0.8)]
    public void Oblique_impact_changes_speed_and_spin(double mu)
    {
        const double e = 0.7, vx = 2, vz = -3, r = 0.1;
        using var s = Solver(default, Floor(mu, e), Body(SolidShape.Sphere(r), new(new(0, 0, 0.2), QuaternionD.Identity), mu, e, new(vx, 0, vz)));
        s.Run(0.1);
        var slow = Math.Min(mu * (1 + e) * -vz, 2.0 / 7 * vx);
        Close(vx - slow, s.Speed(1).Velocity.X, 0.005);
        Close(-e * vz, s.Speed(1).Velocity.Z, 0.005);
        Close(2.5 * slow / r, s.Speed(1).Angular.Y, 0.005);
    }

    [Fact]
    public void Ball_bounces_to_the_height_given_by_restitution()
    {
        using var s = Solver(new(0, 0, -g), Floor(0.3, 0.8), Body(SolidShape.Sphere(0.05), new(new(0, 0, 1.05), QuaternionD.Identity), 0.3, 0.8));
        var before = Energy(s);
        var fall = Math.Sqrt(2 / g);
        s.Run(fall * 1.8);
        Close(0.64, s.Placement(1).Position.Z + 1, 0.005);
        s.Run(10);
        // 弾み終わると、床の上で止まる。
        Assert.InRange(s.Placement(1).Position.Z + 1, -1e-4, 1e-4);
        Assert.InRange(s.Speed(1).Velocity.Length, 0, 1e-6);
        Balanced(s, before, s.Heat);
    }

    [Fact]
    public void Ten_stacked_boxes_stay_in_place()
    {
        const double half = 0.05;
        using var s = Solver(new(0, 0, -g), [Floor(0.5, 0.5), .. Enumerable.Range(0, 10).Select(i =>
            Body(SolidShape.Box(Vector3D.One * half), new(new(0.01 * (i % 3 - 1), 0, half * (2 * i + 1)), QuaternionD.Identity), 0.5, 0.5))]);
        // 判定の 10 秒は一度測ってある。ここでは短くして、崩れ始めないことを確かめる。
        s.Run(3);
        for (var i = 1; i <= 10; i++)
        {
            Assert.InRange(s.Placement(i).Position.Length, 0, 2 * half * 1e-3);
            Assert.InRange(Math.Abs(s.Placement(i).Rotation.W), 1 - 1e-6, 1 + 1e-6);
        }
    }

    /// <summary>重心が支える面の端を越える角度で倒れる。</summary>
    [Theory]
    [InlineData("box", -0.5, false)]
    [InlineData("box", 0.5, true)]
    [InlineData("cylinder", -0.5, false)]
    [InlineData("cylinder", 0.5, true)]
    public void Body_tips_over_at_the_critical_angle(string kind, double more, bool falls)
    {
        var shape = kind == "box" ? SolidShape.Box(new(0.05, 0.05, 0.15)) : SolidShape.Cylinder(0.05, 0.15);
        using var s = Solver(Slope(Math.Atan(1.0 / 3) * 180 / Math.PI + more), Floor(1, 0.5), Body(shape, new(new(0, 0, 0.15), QuaternionD.Identity), 1, 0.5));
        s.Run(3);
        var up = s.Placement(1).Rotation.Rotate(Vector3D.UnitZ).Z;
        if (falls) Assert.InRange(up, -1, 0.1);
        else Assert.InRange(up, 1 - 1e-6, 1);
    }

    /// <summary>いろいろな形を落とす。突き抜けず、エネルギーの収支が合い、やがて止まる。</summary>
    [Fact]
    public void Dropped_shapes_come_to_rest_on_the_floor()
    {
        SolidShape[] shapes = [SolidShape.Box(new(0.05, 0.08, 0.1)), SolidShape.Cylinder(0.05, 0.08), SolidShape.Cone(0.08, 0.08), SolidShape.Torus(0.08, 0.03), SolidShape.Box(new(0.1, 0.1, 0.03))];
        using var s = Solver(new(0, 0, -g), [Floor(0.5, 0.4), .. shapes.Select((shape, i) =>
            Body(shape, new(new(0.03 * i, 0.02 * i, 0.2 + 0.25 * i), QuaternionD.FromEuler(new(0.4 + i, 0.3 * i, 0.2))), 0.5, 0.4))]);
        var before = Energy(s);
        s.Run(5);
        Balanced(s, before, s.Heat);
        for (var i = 1; i <= shapes.Length; i++)
        {
            var (center, _) = s.Bounds(i);
            Assert.InRange(center.Z, 0.02, 0.3);
        }
    }

    [Fact]
    public void Exact_surfaces_agree_with_sampling()
    {
        var random = new Random(1);
        foreach (var shape in new[] { SolidShape.Sphere(0.7), SolidShape.Box(new(0.5, 0.8, 0.3)), SolidShape.Cylinder(0.6, 0.4), SolidShape.Cone(0.5, 0.7), SolidShape.Torus(0.7, 0.25) })
        {
            var reach = -1.0;
            var (count, sum) = (0, Vector3D.Zero);
            var inertia = new Matrix();
            var n = new Vector3D(0.3, -0.5, 0.8).Normalized();
            const int samples = 200_000;
            for (var i = 0; i < samples; i++)
            {
                Vector3D Next(double size) => new Vector3D(random.NextDouble() * 2 - 1, random.NextDouble() * 2 - 1, random.NextDouble() * 2 - 1) * size;
                var p = Next(shape.Radius);
                var (d, normal) = shape.Look(p);
                // 距離の勾配は、外向きの単位法線である。
                if (i < 2000 && Math.Abs(d) > 1e-3)
                {
                    var e = Next(1e-6);
                    Assert.InRange(shape.Look(p + e).Distance - d - Vector3D.Dot(normal, e), -1e-6, 1e-7);
                    Assert.InRange(shape.Look(p - normal * d).Distance, d > 0 ? -1e-9 : -1, 1e-9);
                }
                if (d >= 0)
                    continue;
                (count, sum) = (count + 1, sum + p);
                inertia += Matrix.Inertia(p - shape.Center, 1, 0);
                reach = Math.Max(reach, Vector3D.Dot(n, p));
            }
            Close(shape.Volume, 8 * Math.Pow(shape.Radius, 3) * count / samples, 0.02);
            Assert.InRange((sum * (1.0 / count) - shape.Center).Length, 0, 0.01);
            Close(shape.Inertia.XX, inertia.XX / count, 0.02);
            Close(shape.Inertia.ZZ, inertia.ZZ / count, 0.02);
            Assert.InRange(shape.Reach(n) - reach, 0, 0.06);
        }
    }
}
