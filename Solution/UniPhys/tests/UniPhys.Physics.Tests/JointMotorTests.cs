using ILGPU;
using ILGPU.Runtime.CPU;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>関節の軸に与える角度、往復、トルク、ブレーキ（docs/specification/08_rigid_gravity.md の「関節」）と、それで動く見本のグループ。</summary>
public sealed class JointMotorTests
{
    private const double g = 9.80665, density = 1000;

    /// <summary>Y 軸のまわりに回る、長さ 1 m の水平な棒。</summary>
    private static (RigidSolver Solver, double Mass, double Inertia) Arm(double gravity, Func<double, double, JointMotor?> motor, double brake = 0, (double, double)? range = null)
    {
        var (rod, pose) = (SolidShape.Box(new(0.5, 0.05, 0.05)), new Pose(new(0.5, 0, 0), QuaternionD.Identity));
        var mass = density * 0.1 * 0.1;
        var inertia = mass * (1 + 0.01) / 12 + mass * 0.25;
        var body = new ContinuumBody(new(density, 1e10, 0.3), p => rod.Look(p - pose.Position).Distance < 0, new(0, -0.05, -0.05), new(1, 0.05, 0.05), _ => Vector3D.Zero) { Exact = (rod, pose), Contact = new(0.5, 0) };
        return (new([body], [0.01], gravity: new(0, 0, -gravity), joints: [new RigidJoint(JointKind.Hinge, RigidJoint.Space, 0, default, Vector3D.UnitY) { Motor = motor(mass, inertia), Brake = brake, Range = range }]), mass, inertia);
    }

    private static void Run(RigidSolver solver, double time)
    {
        for (var i = 0; i < Math.Round(time * 240); i++)
            solver.Run(1.0 / 240);
    }

    /// <summary>モーターが姿勢を保つ間に、1つ飛ばした部品どうしが触れていても、計算は壊れない。押し付けるモーターは、強さの上限までで止まる。</summary>
    [Theory]
    [InlineData(0)]
    [InlineData(0.3)]
    [InlineData(-0.3)]
    public void Parts_held_by_motors_can_touch_each_other(double angle)
    {
        var rod = SolidShape.Box(new(0.25, 0.05, 0.05));
        ContinuumBody Part(double x, double z)
        {
            var pose = new Pose(new(x, 0, z), QuaternionD.Identity);
            return new(new(density, 1e10, 0.3), p => rod.Look(p - pose.Position).Distance < 0, pose.Position - new Vector3D(0.25, 0.05, 0.05), pose.Position + new Vector3D(0.25, 0.05, 0.05), _ => Vector3D.Zero) { Exact = (rod, pose), Contact = new(0.5, 0) };
        }
        // 1つ目と3つ目は、端の面が触れている。2つ目は、その上に渡してある。
        RigidJoint Hold(int first, double x, double target) => new(JointKind.Hinge, first, first + 1, new(x, 0, 0.1), Vector3D.UnitY) { Motor = new JointMotor.Placing(target, 4, 50) };
        using var s = new RigidSolver([Part(0, 0), Part(0.25, 0.2), Part(0.5 + 1e-6, 0)], [0.01, 0.01, 0.01], joints: [Hold(0, 0.1, 0), Hold(1, 0.4, angle)]);
        Run(s, 1);
        Assert.InRange(s.Totals().Sum(t => t.KineticEnergy), 0, 1e-3);
        Assert.True(s.Totals().Aggregate((a, b) => a + b).Momentum.Length < 1e-9);
        for (var i = 0; i < 2; i++)
            Assert.InRange(Math.Abs(s.JointAt(i).Effort), 0, 50 * (1 + 1e-9));
    }

    [Fact]
    public void Dry_friction_takes_a_constant_torque_and_no_load_speed_limits_a_motor()
    {
        var rod = SolidShape.Box(new(0.5, 0.05, 0.05));
        var pose = new Pose(new(0.5, 0, 0), QuaternionD.Identity);
        var body = new ContinuumBody(new(density, 1e10, 0.3), p => rod.Look(p - pose.Position).Distance < 0, new(0, -0.05, -0.05), new(1, 0.05, 0.05), _ => Vector3D.Zero) { Exact = (rod, pose), Contact = new(0.5, 0) };
        var inertia = density * 0.01 * (1 + 0.01) / 12 + density * 0.01 * 0.25;
        double Speed(double torque, double friction, double noLoad, double time)
        {
            var joint = new RigidJoint(JointKind.Hinge, RigidJoint.Space, 0, default, Vector3D.UnitY) { Motor = new JointMotor.Pushing(torque), Friction = friction, NoLoadSpeed = noLoad };
            using var s = new RigidSolver([body], [0.01], gravity: default, joints: [joint]);
            Run(s, time);
            return s.JointAt(0).Speed;
        }
        // 摩擦 1 N·m を引いた残りで加速し、摩擦より弱いトルクでは回り出さない。
        Assert.Equal(2 / inertia * 0.5, Speed(3, 1, 0, 0.5), 1e-9);
        Assert.Equal(0, Speed(0.9, 1, 0, 0.5), 1e-9);
        // I dω/dt = τ (1 − ω/ω0) の解。1ステップごとの前進の差は、ステップの長さに比例する。
        var expected = 2 * (1 - Math.Exp(-3 * 1.0 / (inertia * 2)));
        Assert.InRange(Speed(3, 0, 2, 1), expected * 0.99, expected * 1.01);
    }

    [Fact]
    public void Constant_torque_gives_constant_angular_acceleration()
    {
        var (s, _, inertia) = Arm(0, (_, i) => new JointMotor.Pushing(-3 * i));
        using (s)
        {
            Run(s, 0.5);
            Assert.Equal(-3 * 0.5, s.JointAt(0).Speed, 1e-9);
            Assert.Equal(-3 * 0.25 / 2, s.JointAt(0).Value, 1e-5);
            Assert.Equal(-3 * inertia, s.JointAt(0).Effort, 1e-9);
            Assert.Equal(1, s.Work / s.Totals()[0].KineticEnergy, 1e-5);
        }
    }

    /// <summary>重さに勝てる強さなら、角度に着いて保つ。その時のトルクは、重さのモーメントと釣り合う。</summary>
    [Theory]
    [InlineData(-0.7)]
    [InlineData(0.5)]
    public void Set_angle_is_reached_and_held_against_gravity(double angle)
    {
        var (s, mass, _) = Arm(g, (m, _) => new JointMotor.Placing(angle, 2, 3 * m * g * 0.5));
        using (s)
        {
            var before = s.Totals()[0].Energy;
            for (var i = 0; i < 480; i++)
                s.Run(1.0 / 240);
            Assert.Equal(angle, s.JointAt(0).Value, 1e-6);
            // Y 軸のまわりの正の回転で棒の先は下がるので、支えるトルクは負になる。
            Assert.Equal(-mass * g * 0.5 * Math.Cos(angle), s.JointAt(0).Effort, 1e-4 * mass * g);
            Assert.Equal(before + s.Work - s.Heat, s.Totals()[0].Energy, 1e-3 * mass * g);
        }
    }

    /// <summary>重さに負ける強さのモーターは、上限のトルクを出しながら下がる。</summary>
    [Fact]
    public void Weak_motor_gives_way_with_its_largest_torque()
    {
        var (s, mass, _) = Arm(g, (m, _) => new JointMotor.Placing(0, 2, 0.5 * m * g * 0.5));
        using (s)
        {
            Run(s, 0.2);
            Assert.True(s.JointAt(0).Value > 0.1);
            Assert.Equal(-0.25 * mass * g, s.JointAt(0).Effort, 1e-9 * mass * g);
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Swing_follows_the_sine_with_its_delay(bool oneSided)
    {
        const double reach = 0.4, period = 0.8, phase = 1.1;
        var (s, _, _) = Arm(g, (_, _) => new JointMotor.Swinging(0.1, reach, period, phase, oneSided, 100, 1e6));
        using (s)
        {
            for (var i = 1; i <= 480; i++)
            {
                s.Run(1.0 / 240);
                var sin = Math.Sin(2 * Math.PI * i / 240 / period - phase);
                if (i > 120)
                    Assert.Equal(0.1 + reach * (oneSided ? Math.Max(0, sin) : sin), s.JointAt(0).Value, 0.03 * reach);
            }
        }
    }

    /// <summary>ブレーキのトルクで決まる時間で止まり、その後は重さに負けずに止まったまま。</summary>
    [Fact]
    public void Brake_stops_the_turning_and_holds_it()
    {
        var (s, mass, inertia) = Arm(0, (_, i) => new JointMotor.Pushing(4 * i));
        using (s)
        {
            Run(s, 0.5);
            s.SetMotor(0, null, 10 * inertia);
            Run(s, 0.1);
            Assert.Equal(2 - 1, s.JointAt(0).Speed, 1e-6);
            Run(s, 0.2);
            var stopped = s.JointAt(0).Value;
            Assert.Equal(0, s.JointAt(0).Speed, 1e-9);
            Run(s, 0.5);
            Assert.Equal(stopped, s.JointAt(0).Value, 1e-9);
            Assert.True(mass > 0);
        }
    }

    /// <summary>範囲の外の角度を目指しても、範囲の端で止まる。</summary>
    [Fact]
    public void Motor_does_not_push_through_the_end_of_the_range()
    {
        var (s, _, _) = Arm(g, (_, _) => new JointMotor.Placing(-2, 5, 1e5), range: (-0.5, 0.5));
        using (s)
        {
            for (var i = 0; i < 240; i++)
            {
                s.Run(1.0 / 240);
                Assert.InRange(s.JointAt(0).Value, -0.5 - 1e-4, 0.5);
            }
            Assert.Equal(-0.5, s.JointAt(0).Value, 1e-4);
        }
    }

    // ---- 見本 ----

    private static string Scenes([System.Runtime.CompilerServices.CallerFilePath] string here = "") => Path.Combine(Path.GetDirectoryName(here)!, "..", "..", "scenes");
    private static Scene Load(string name) => SceneSerializer.Load(Path.Combine(Scenes(), $"m2-{name}.uniphys.json"), out _);

    private static void With(Scene scene, Action<SceneWorld> check)
    {
        using var context = Context.Create(b => b.CPU());
        using var accelerator = context.CreateCPUAccelerator(0);
        using var world = new SceneWorld(scene, accelerator, _ => null);
        check(world);
        Assert.InRange(Math.Abs(world.Look().Total.EnergyError), 0, 0.01);
    }

    private static void Run(SceneWorld world, double time, Controls controls = default)
    {
        world.Operate(controls);
        for (var i = 0; i < time * 240; i++)
            world.Step();
        Assert.Null(world.Halt);
    }

    private static SceneNode Named(Scene scene, string name) => scene.Nodes.Values.Single(n => n.Name == name);

    [Fact]
    public void Car_drives_steers_and_brakes()
    {
        var scene = Load("car");
        var body = Named(scene, "車体").Id;
        With(scene, world =>
        {
            Run(world, 1.5, new(1, 0, 0));
            var straight = world.Look();
            Assert.True(straight.Poses[body].Position.X > 1.5 && Math.Abs(straight.Poses[body].Position.Y) < 0.01);
            Run(world, 1, new(0.5, 1, 0));
            // 左へ曲がる。
            Assert.InRange(world.Look().Poses[body].Rotation.ToEuler().Z, 0.3, 2);
            Run(world, 1.5, new(0, 0, 1));
            Assert.True(world.Look().Bodies[body].Velocity.Length < 0.01);
        });
    }

    /// <summary>曲がりながら走り出しても、内側の後輪に重さがかからなくなって空回りすることが無い。</summary>
    [Fact]
    public void Turning_car_keeps_its_weight_on_every_wheel()
    {
        var scene = Load("car");
        Guid body = Named(scene, "車体").Id, inner = Named(scene, "左後輪").Id;
        With(scene, world =>
        {
            Run(world, 0.3, new(1, 0.5, 0));
            var poses = world.Look().Poses;
            var turned = (poses[body].Rotation.Conjugate() * poses[inner].Rotation).Normalized();
            // 半径 0.3 m の車輪。内側は、車体の中央より少し短い道を通る。
            var rolled = 0.3 * 2 * Math.Atan2(turned.Y, turned.W);
            var gone = (poses[body].Position - scene.WorldPose(body).Position).Length;
            Assert.InRange(rolled / gone, 0.8, 1.02);
        });
    }

    [Fact]
    public void Quadruped_walks_by_friction_and_turns()
    {
        var scene = Load("quadruped");
        var body = Named(scene, "胴体").Id;
        With(scene, world =>
        {
            Run(world, 0.3);
            Assert.True(world.Look().Poses[body].Position.Length < 0.01);
            Run(world, 2.5, new(1, 0, 0));
            var pose = world.Look().Poses[body];
            Assert.True(pose.Position.X > 1);
            Run(world, 2, new(0.6, 1, 0));
            var turned = world.Look().Poses[body].Rotation;
            Assert.True(turned.ToEuler().Z - pose.Rotation.ToEuler().Z > 0.2);
            Assert.True(turned.Rotate(Vector3D.UnitZ).Z > 0.9);
        });
    }

    /// <summary>歩いている途中で操作を急に変えても、四足歩行ロボットは転ばない。</summary>
    [Theory]
    [InlineData(1, 0, 1, -1)]
    [InlineData(-1, 0, 1, 0)]
    [InlineData(0.6, 1, -0.6, -1)]
    public void Quadruped_stays_up_when_the_controls_change_suddenly(double drive, double steer, double nextDrive, double nextSteer)
    {
        var scene = Load("quadruped");
        var body = Named(scene, "胴体").Id;
        With(scene, world =>
        {
            Run(world, 1.7, new(drive, steer, 0));
            Run(world, 2.5, new(nextDrive, nextSteer, 0));
            Assert.True(world.Look().Poses[body].Rotation.Rotate(Vector3D.UnitZ).Z > 0.9);
        });
    }

    /// <summary>マネキンは自分の関節の力だけで立ち、再生中に変えた角度へ腕を上げる。</summary>
    [Fact]
    public void Mannequin_stands_and_takes_a_pose_while_running()
    {
        var scene = Load("mannequin");
        var (chest, hand, shoulder) = (Named(scene, "胸").Id, Named(scene, "左手").Id, Named(scene, "左肩（前後に上げる）").Id);
        With(scene, world =>
        {
            Run(world, 0.3);
            var low = world.Look().Poses[hand].Position.Z;
            var raised = SceneEditor.Apply(scene, new SceneEdit.SetProperty(shoulder, TraitKeys.Joint, "angle", new PropertyValue.Real(-2.5)));
            Assert.False(raised.RequiresReset);
            world.Adapt(raised.Scene);
            Run(world, 1.2);
            var view = world.Look();
            Assert.Equal(-2.5, view.Bodies[shoulder].Joint!.Value, 0.01);
            Assert.True(view.Poses[hand].Position.Z > low + 0.8);
            Assert.True(view.Poses[chest].Rotation.Rotate(Vector3D.UnitZ).Z > 0.95);
        });
    }

    /// <summary>「追加」から置くグループは、デモの中のものと同じで、2つ並べても動かせる。</summary>
    [Theory]
    [InlineData("mannequin", "マネキン")]
    [InlineData("car", "車")]
    [InlineData("quadruped", "四足歩行ロボット")]
    public void Sample_groups_match_the_demo_scenes(string file, string name)
    {
        var part = SceneSerializer.LoadGroup(Path.Combine(Scenes(), "groups", $"{file}.uniphys-group.json"), out _);
        var scene = Load(file);
        Assert.Equal(SceneSerializer.SerializeGroup(SceneEditor.Extract(scene, Named(scene, name).Id)), SceneSerializer.SerializeGroup(part));
        var twice = SceneEditor.Apply(scene, new SceneEdit.InsertGroup(Guid.NewGuid(), part, GroupShape.FreePlace(scene, part, _ => null))).Scene;
        With(twice, world => Run(world, 0.05));
    }

    /// <summary>見本の地面は、先に置いた物の下に、上の面を z = 0 にして入る。端のほうでも、見本を支える。</summary>
    [Theory]
    [InlineData(0)]
    [InlineData(480)]
    public void Sample_ground_supports_the_samples(double x)
    {
        Scene Part(string file) => SceneSerializer.LoadGroup(Path.Combine(Scenes(), "groups", $"{file}.uniphys-group.json"), out _);
        var (ground, mannequin) = (Part("ground"), Part("mannequin"));
        Guid id = Guid.NewGuid(), figure = Guid.NewGuid();
        var scene = SceneEditor.Apply(Scene.Create() with { Gravity = new(0, 0, -9.80665) }, new SceneEdit.InsertGroup(figure, mannequin, new(x, x, -0.001))).Scene;
        var offset = GroupShape.FreePlace(scene, ground, _ => null);
        Assert.Equal(Vector3D.Zero, offset);
        scene = SceneEditor.Apply(scene, new SceneEdit.InsertGroup(id, ground, offset)).Scene;
        scene = SceneEditor.Apply(scene, new SceneEdit.SetPose(figure, new(new(x, x, 0), QuaternionD.Identity))).Scene;
        var box = (SceneObject)scene.Nodes[id];
        Assert.Equal(new(1000, 1000, 1), box.Trait(TraitKeys.Shape)!.Vector("size"));
        Assert.Equal(0, box.Pose.Position.Z + 0.5);
        var chest = Named(scene, "胸").Id;
        With(scene, world =>
        {
            var before = world.Look().Poses[chest].Position;
            Run(world, 1);
            Assert.True((world.Look().Poses[chest].Position - before).Length < 0.01);
        });
    }
}
