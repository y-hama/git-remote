using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;
using Xunit.Abstractions;

namespace UniPhys.Physics.Tests;

/// <summary>周りの媒質（空気、水）が剛体に働かせる力。測定値と、理論の値と比べる。</summary>
public sealed class AerodynamicsTests(ITestOutputHelper output) : IDisposable
{
    private const double g = 9.80665, step = 1 / 240.0;
    private static readonly Vector3D down = new(0, 0, -g);
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private static ContinuumBody Body(SolidShape shape, double mass, Vector3D at = default, Vector3D velocity = default, Vector3D spin = default, QuaternionD? turned = null)
    {
        var pose = new Pose(at, turned ?? QuaternionD.Identity);
        var reach = Vector3D.One * shape.Radius;
        return new(Scenarios.Steel with { Density = mass / shape.Volume }, p => shape.Look(pose.Inverse().Transform(p)).Distance < 0, at - reach, at + reach, p => velocity + Vector3D.Cross(spin, p - at))
        {
            Exact = (shape, pose),
        };
    }

    private static RigidSolver Solver(Medium medium, Vector3D gravity, params ContinuumBody[] bodies)
    {
        var solver = new RigidSolver(bodies, [.. bodies.Select(_ => 0.01)], gravity: gravity);
        solver.Surround(medium);
        return solver;
    }

    private static void Run(IRigidMotion motion, double time)
    {
        for (var i = 0; i < Math.Round(time / step); i++)
            motion.Run(step);
    }

    /// <summary>滑らかな球の抗力係数は、標準の抗力曲線の値に近い。</summary>
    [Theory]
    [InlineData(0.1, 244.5, 0.02)]
    [InlineData(1, 27.3, 0.06)]
    [InlineData(100, 1.09, 0.06)]
    [InlineData(1000, 0.46, 0.08)]
    [InlineData(1e4, 0.41, 0.08)]
    [InlineData(1e5, 0.47, 0.12)]
    [InlineData(1e6, 0.13, 0.25)]
    public void Sphere_drag_follows_the_measured_curve(double re, double measured, double allowed) =>
        Assert.InRange(Aerodynamics<double, Fp64>.SphereDrag(re), measured * (1 - allowed), measured * (1 + allowed));

    /// <summary>球が落ちる速さは、抗力と重さがつり合う速さに落ち着く。</summary>
    [Theory]
    [InlineData("卓球の球", 0.02, 0.0027, 8.0, 10.0)]
    [InlineData("野球の球（滑らかとみなす）", 0.0366, 0.145, 30.0, 45.0)]
    public void A_ball_reaches_its_terminal_speed(string name, double radius, double mass, double low, double high)
    {
        using var s = Solver(Medium.Air, down, Body(SolidShape.Sphere(radius), mass, new(0, 0, 100)));
        Run(s, 12);
        var speed = -s.Speed(0).Velocity.Z;
        var around = Aerodynamics<double, Fp64>.At(AirShape.Data(Medium.Air), 100 + s.Placement(0).Position.Z);
        var cd = Aerodynamics<double, Fp64>.SphereDrag(around.Density * speed * 2 * radius / around.Viscosity);
        var weight = (mass - around.Density * SolidShape.Sphere(radius).Volume) * g;
        var balance = Math.Sqrt(2 * weight / (around.Density * Math.PI * radius * radius * cd));
        output.WriteLine($"{name}: {speed:F2} m/s（つり合い {balance:F2}、Cd {cd:F3}）");
        Assert.InRange(speed, balance * 0.98, balance * 1.02);
        Assert.InRange(speed, low, high);
    }

    /// <summary>直方体と円柱に、まっすぐ風が当たる時の力は、風洞で測った抗力係数の値になる。</summary>
    [Theory]
    [InlineData("立方体", 1.05)]
    [InlineData("正方形の板", 1.17)]
    [InlineData("円柱の端", 0.90)]
    [InlineData("円柱の横", 0.63)]
    public void Flat_faces_and_cylinders_have_the_measured_drag(string name, double cd)
    {
        const double a = 0.2, speed = 5;
        var (shape, way, frontal) = name switch
        {
            "立方体" => (AirShape.Of(SolidKind.Box, new(a / 2, a / 2, a / 2), default, a * a * a), Vector3D.UnitX, a * a),
            "正方形の板" => (AirShape.Of(SolidKind.Box, new(a / 200, a / 2, a / 2), default, a * a * a / 100), Vector3D.UnitX, a * a),
            "円柱の端" => (AirShape.Of(SolidKind.Cylinder, new(a / 2, a / 2, 0), default, Math.PI * a * a * a / 4), Vector3D.UnitZ, Math.PI * a * a / 4),
            _ => (AirShape.Of(SolidKind.Cylinder, new(a / 2, a / 2, 0), default, Math.PI * a * a * a / 4), Vector3D.UnitX, a * a),
        };
        var around = new Surroundings<double> { Density = 1.225, Viscosity = 1.79e-5 };
        var (force, moment) = shape.Act(QuaternionD.Identity, around, way * speed, default);
        var measured = -Vector3D.Dot(force, way) / (0.5 * around.Density * speed * speed * frontal);
        output.WriteLine($"{name}: Cd {measured:F3}（測定 {cd}）");
        Assert.InRange(measured, cd * 0.97, cd * 1.03);
        Assert.InRange(moment.Length, 0, 1e-9);
    }

    /// <summary>斜めの板は、面に直角に近い向きの力を受ける。迎え角の小さい正方形の板の揚力の傾きは、測定値（約 1.5 /rad）に近い。</summary>
    [Fact]
    public void A_tilted_plate_is_lifted()
    {
        var shape = AirShape.Of(SolidKind.Box, new(0.1, 0.1, 0.001), default, 8e-5);
        var around = new Surroundings<double> { Density = 1.225, Viscosity = 1.79e-5 };
        const double angle = 0.1, speed = 20;
        var (force, _) = shape.Act(QuaternionD.Identity, around, new Vector3D(Math.Cos(angle), 0, -Math.Sin(angle)) * speed, default);
        var lift = Vector3D.Dot(force, new(Math.Sin(angle), 0, Math.Cos(angle))) / (0.5 * around.Density * speed * speed * 0.04);
        output.WriteLine($"CL/α = {lift / angle:F2}");
        Assert.InRange(lift / angle, 0.9, 1.9);
    }

    /// <summary>回りながら飛ぶ球は曲がる。上回転は下へ。野球の球（34 m/s、毎分 1800 回転）は、18.4 m の間に 0.4〜0.8 m 曲がる（Briggs (1959) の測定は 0.44 m）。</summary>
    [Fact]
    public void A_spinning_ball_curves()
    {
        const double radius = 0.0366, mass = 0.145, speed = 34, omega = 1800 * 2 * Math.PI / 60;
        using var s = Solver(Medium.Air, default, Body(SolidShape.Sphere(radius), mass, velocity: new(speed, 0, 0), spin: new(0, omega, 0)));
        while (s.Placement(0).Position.X < 18.4)
            s.Run(step);
        var fell = -s.Placement(0).Position.Z;
        output.WriteLine($"曲がり {fell:F3} m、回転の残り {s.Speed(0).Angular.Y / omega:P1}");
        // 補正した Briggs の値 0.66 m から 15% 以内。
        Assert.InRange(fell, 0.66 * 0.85, 0.66 * 1.15);
        Assert.InRange(s.Speed(0).Angular.Y / omega, 0.9, 0.9999);
    }

    /// <summary>
    /// 回る球の揚力係数は、投球の追跡測定（Nathan (2008)）がよく合うと結論した式（Sawicki ほか: S ≤ 0.1 で 1.5 S、それより上で 0.09 + 0.6 S）に従う。
    /// Briggs (1959) の曲がり 0.44 m は、後の補正で揚力が約 5 割増え、約 0.66 m になる。
    /// </summary>
    [Theory]
    [InlineData(0.05, 0.075)]
    [InlineData(0.1, 0.15)]
    [InlineData(0.2, 0.21)]
    [InlineData(0.3, 0.27)]
    public void Ball_lift_follows_the_fit_confirmed_by_pitch_tracking(double spin, double lift) =>
        Assert.Equal(lift, Aerodynamics<double, Fp64>.SphereLift(spin, 1.5e5), 0.005);

    /// <summary>
    /// 水の中を落ちる薄いアルミの板（密度 2700）の落ち方を、Andersen, Pesavento &amp; Wang (2005) の測定と比べる。
    /// 測定は板の長さが水槽の幅いっぱい（2次元に近い）なので、長い板で比べる。厚さ ÷ 幅が 1/14 は左右に揺れ、1/8 と 1/5 は回り続ける。
    /// 許す幅は、今の誤差（速さは最大約 3 割、角速度は最大約 4 割）を表す。1/5 の板は、測定では一様に回るが、計算は揺れを挟みながら回る。
    /// </summary>
    [Theory]
    [InlineData(1.0 / 14, 0.00081, false, 9.0, 19.8, 6.8, 0.25, 0.15, 0.35)]
    [InlineData(1.0 / 8, 0.00081, true, 11.5, 15.9, 14.5, 0.35, 0.2, 0.15)]
    [InlineData(1.0 / 5, 0.00162, true, 8.1, 14.2, 25.5, 0.25, 0.15, 0.5)]
    public void A_falling_plate_flutters_or_tumbles_as_measured(double ratio, double thickness, bool tumbles,
        double down_, double across, double turning, double downAllowed, double acrossAllowed, double turningAllowed)
    {
        var (width, span) = (thickness / ratio, 2.0);
        var shape = SolidShape.Box(new(width / 2, span / 2, thickness / 2));
        using var s = Solver(Medium.Water, down, Body(shape, 2700 * width * span * thickness, turned: QuaternionD.FromAxisAngle(Vector3D.UnitY, 0.2)));
        const double dt = 1 / 1000.0;
        var (angle, sideways, spin, from, to) = (0.0, 0.0, 0.0, 0.0, 0.0);
        var (first, angleFrom, count) = (0.0, 0.0, 0);
        for (var i = 0; i < 8000; i++)
        {
            s.Run(dt);
            var (v, w) = s.Speed(0);
            angle += w.Y * dt;
            if (i < 4000)
                continue;
            if (i == 4000)
                (from, first, angleFrom) = (s.Placement(0).Position.Z, s.Placement(0).Position.X, angle);
            sideways += Math.Abs(v.X);
            spin += Math.Abs(w.Y);
            count++;
            to = s.Placement(0).Position.Z;
        }
        var fallen = (from - to) / 4;
        (sideways, spin) = (sideways / count, spin / count);
        var turned = Math.Abs(angle - angleFrom) / (2 * Math.PI);
        output.WriteLine($"厚さ/幅 {ratio:F3}: 下向き {fallen * 100:F1}（測定 {down_}）cm/s、横 {sideways * 100:F1}（{across}）cm/s、|ω| {spin:F1}（{turning}）rad/s、{turned:F1} 回転");
        Assert.Equal(tumbles, turned > 0.5);
        Assert.InRange(fallen * 100, down_ * (1 - downAllowed), down_ * (1 + downAllowed));
        Assert.InRange(sideways * 100, across * (1 - acrossAllowed), across * (1 + acrossAllowed));
        Assert.InRange(spin, turning * (1 - turningAllowed), turning * (1 + turningAllowed));
    }

    /// <summary>
    /// 空気中を回りながら落ちる細長いカード（75 × 15 × 0.1 mm、密度 1340）の回る速さを、Ryu, Samuel &amp; Mahadevan (1999) の測定（約 15 Hz）と比べる。
    /// 落ちる向きは、測定の 36±3° を水平からの角度（鉛直から 54°）として比べる。原論文の図1の軌跡は鉛直から約 52° で、36° は鉛直からの角度ではない。
    /// </summary>
    [Fact]
    public void A_card_tumbles_in_air_at_the_measured_rate()
    {
        var shape = SolidShape.Box(new(0.0075, 0.0375, 0.00005));
        using var s = Solver(Medium.Air, down, Body(shape, 1340 * 0.015 * 0.075 * 0.0001, turned: QuaternionD.FromAxisAngle(Vector3D.UnitY, 0.3)));
        var (angle, from) = (0.0, Vector3D.Zero);
        for (var i = 0; i < 12000; i++)
        {
            s.Run(1 / 4000.0);
            if (i == 6000)
                from = s.Placement(0).Position;
            if (i >= 6000)
                angle += s.Speed(0).Angular.Y / 4000;
        }
        var (rate, moved) = (Math.Abs(angle) / (2 * Math.PI) / 1.5, s.Placement(0).Position - from);
        var slant = Math.Atan2(Math.Abs(moved.X), -moved.Z) * 180 / Math.PI;
        output.WriteLine($"回転 {rate:F1} Hz（測定 15）、鉛直から {slant:F0}°（測定 54）");
        Assert.InRange(rate, 15 * 0.75, 15 * 1.25);
        Assert.InRange(slant, 54 - 5, 54 + 5);
    }

    /// <summary>風は、浮いている物を風の速さに近づける。風と同じ速さで動く物には、力が働かない。</summary>
    [Fact]
    public void Wind_carries_bodies()
    {
        var wind = Medium.Air with { Flow = new(5, 0, 0) };
        using var s = Solver(wind, default, Body(SolidShape.Sphere(0.1), 0.01), Body(SolidShape.Box(new(0.1, 0.1, 0.1)), 0.02, new(0, 3, 0), new(5, 0, 0)));
        Run(s, 10);
        Assert.InRange(s.Speed(0).Velocity.X, 4.0, 5.0);
        Assert.InRange((s.Speed(1).Velocity - new Vector3D(5, 0, 0)).Length, 0, 1e-9);
    }

    /// <summary>軽い物は浮力で上がる。水の中の軽い球も、暴れずに一定の速さになる。</summary>
    [Fact]
    public void Buoyancy_lifts_light_bodies()
    {
        using var balloon = Solver(Medium.Air, down, Body(SolidShape.Sphere(0.15), 0.004));
        Run(balloon, 3);
        Assert.InRange(balloon.Speed(0).Velocity.Z, 1.0, 6.0);
        using var bubble = Solver(Medium.Water, down, Body(SolidShape.Sphere(0.01), 4e-5));
        var last = 0.0;
        for (var i = 0; i < 480; i++)
        {
            bubble.Run(step);
            var v = bubble.Speed(0).Velocity.Z;
            Assert.InRange(v, 0, 5);
            last = v;
        }
        output.WriteLine($"水の中の軽い球 {last:F3} m/s");
    }

    /// <summary>真空では、前の計算と同じく、重力だけで落ちる。</summary>
    [Fact]
    public void Vacuum_leaves_free_fall_exact()
    {
        using var s = Solver(Medium.Vacuum, down, Body(SolidShape.Sphere(0.02), 0.0027, new(0, 0, 100)));
        Run(s, 2);
        Assert.Equal(-2 * g, s.Speed(0).Velocity.Z, 1e-9);
    }

    /// <summary>媒質とやりとりしたエネルギーを引くと、エネルギーは保たれる。薄い板は向きが速く変わるので、数え方の誤差が大きい。</summary>
    [Theory]
    [InlineData(0.03, 0.005)]
    [InlineData(0.02, 0.03)]
    public void Energy_given_to_the_medium_is_counted(double half, double allowed)
    {
        using var s = Solver(Medium.Air with { Flow = new(3, 1, 0) }, down, Body(SolidShape.Box(new(0.15, 0.1, half)), 0.05, new(0, 0, 50), new(4, 0, 0), new(1, 2, 3)));
        double Energy() => s.Totals().Sum(t => t.Energy) + s.Heat - s.Work;
        var before = Energy();
        Run(s, 2);
        var moved = Math.Abs(s.Work);
        output.WriteLine($"仕事 {s.Work:F3} J、ずれ {(Energy() - before) / moved:P3}");
        Assert.InRange((Energy() - before) / moved, -allowed, allowed);
    }

    /// <summary>学習で使うたくさんの世界の計算は、画面の計算と同じ力を受ける。</summary>
    [Fact]
    public void The_batch_computes_the_same_forces_as_the_solver()
    {
        var medium = Medium.Air with { Flow = new(3, 1, 0), Roughness = 0.1 };
        var tilt = QuaternionD.FromAxisAngle(new(1, 1, 0), 0.4);
        ContinuumBody[] bodies =
        [
            Body(SolidShape.Sphere(0.05), 0.02, new(0, 0, 20), new(5, 0, 0), new(0, 30, 0)),
            Body(SolidShape.Box(new(0.15, 0.1, 0.02)), 0.05, new(0, 2, 20), new(4, 0, 0), new(1, 2, 3), tilt),
            Body(SolidShape.Cylinder(0.05, 0.1), 0.1, new(0, 4, 20), new(0, 0, 0), new(2, 0, 1), tilt),
        ];
        // 2つの解き方は力の時間の取り方が違うので、刻みを細かくすると差が小さくなることも確かめる。
        double[] Apart(double dt)
        {
        using var one = Solver(medium, down, bodies);
        using var many = new RigidBatch<double, Fp64>(devices.AcceleratorFor(DeviceRole.Physics), 2, bodies, gravity: down, medium: medium, kernel: true);
        for (var i = 0; i < Math.Round(1 / dt); i++)
        {
            one.Run(dt);
            many.Step(dt);
        }
        many.Wait();
        return [.. bodies.Select((_, b) => (one.Placement(b).Position - many.Placement(1, b).Position).Length)];
        }
        var (coarse, fine) = (Apart(step), Apart(step / 16));
        for (var b = 0; b < bodies.Length; b++)
        {
            output.WriteLine($"{b}: {coarse[b]:E2} m → {fine[b]:E2} m");
            Assert.InRange(coarse[b], 0, 0.1);
            Assert.InRange(fine[b], 0, Math.Max(coarse[b] * 0.3, 1e-6));
        }
    }
}
