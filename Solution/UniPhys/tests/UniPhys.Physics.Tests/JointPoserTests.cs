using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>フィックスした関節でつながった物が、一緒に動く（docs/specification/02_scene_model.md の「フィックス」）。</summary>
public sealed class JointPoserTests
{
    private const double degree = Math.PI / 180;

    private static Scene Apply(Scene scene, params SceneEdit[] edits) => SceneEditor.Apply(scene, new SceneEdit.Batch([.. edits])).Scene;
    private static Scene Edit(Scene scene, SceneEdit edit) => Apply(scene, JointPoser.Follow(scene, edit, _ => null));
    private static SceneEdit Set(Guid id, string key, PropertyValue value) => new SceneEdit.SetProperty(id, TraitKeys.Joint, key, value);
    private static PropertyValue Text(string value) => new PropertyValue.Text(value);
    private static PropertyValue Real(double value) => new PropertyValue.Real(value);

    private static (Scene, Guid) Box(Scene scene, Vector3D at, Vector3D size, Guid? parent = null, bool still = false)
    {
        var id = Guid.NewGuid();
        return (Apply(scene, new SceneEdit.AddObject(id, $"箱{scene.Nodes.Count}", parent, [TraitKeys.Shape, TraitKeys.Appearance, TraitKeys.Dynamics]), new SceneEdit.SetPose(id, new(at, QuaternionD.Identity)),
            new SceneEdit.SetProperty(id, TraitKeys.Shape, "kind", Text("box")), new SceneEdit.SetProperty(id, TraitKeys.Shape, "size", new PropertyValue.Vector(size)),
            new SceneEdit.SetProperty(id, TraitKeys.Dynamics, "model", Text(still ? "fixed" : "rigid"))), id);
    }

    /// <summary>axis を軸とする、フィックスした関節。</summary>
    private static (Scene, Guid) Join(Scene scene, string kind, Guid? first, Guid? second, Vector3D at, Vector3D axis, double? range = null, Guid? parent = null)
    {
        var id = Guid.NewGuid();
        var turn = Vector3D.Cross(Vector3D.UnitZ, axis) is { Length: > 1e-9 } c ? QuaternionD.FromAxisAngle(c, Math.Acos(Math.Clamp(axis.Z, -1, 1))) : QuaternionD.Identity;
        List<SceneEdit> edits = [new SceneEdit.AddObject(id, $"関節{scene.Nodes.Count}", parent, [TraitKeys.Joint]), new SceneEdit.SetPose(id, new(at, turn)), Set(id, "kind", Text(kind)),
            Set(id, "first", new PropertyValue.Reference(first)), Set(id, "second", new PropertyValue.Reference(second)), Set(id, "fix", Text("on"))];
        if (range is { } r)
            edits.AddRange(kind switch
            {
                "hinge" => [Set(id, "turnRange", Text("limited")), Set(id, "low", Real(-r)), Set(id, "high", Real(r))],
                "ball" => [Set(id, "coneRange", Text("limited")), Set(id, "cone", Real(r))],
                _ => new SceneEdit[] { Set(id, "shiftRange", Text("limited")), Set(id, "near", Real(-r)), Set(id, "far", Real(r)) },
            });
        return (Apply(scene, [.. edits]), id);
    }

    private static Scene Move(Scene scene, Guid id, Vector3D by) => Edit(scene, new SceneEdit.SetPose(id, scene.Nodes[id].Pose with { Position = scene.Nodes[id].Pose.Position + by }));
    private static Scene Turn(Scene scene, Guid id, Vector3D axis, double angle) => Edit(scene, new SceneEdit.SetPose(id, scene.Nodes[id].Pose with { Rotation = QuaternionD.FromAxisAngle(axis, angle) * scene.Nodes[id].Pose.Rotation }));
    private static double Value(Scene scene, Guid joint, string key = "turnStart") => ((SceneObject)scene.Nodes[joint]).Trait(TraitKeys.Joint)!.Real(key);

    private static void Near(Vector3D expected, Vector3D actual, double most = 1e-7) => Assert.True((expected - actual).Length <= most, $"{expected} ≠ {actual}");

    /// <summary>before と after で、すべての関節の位置と軸が、両側の物から見て同じ所にあり、範囲の中にある。</summary>
    private static void Whole(Scene before, Scene after)
    {
        foreach (var joint in before.Nodes.Values.Where(JointPoser.IsFixed).Cast<SceneObject>())
        {
            var trait = ((SceneObject)after.Nodes[joint.Id]).Trait(TraitKeys.Joint)!;
            Pose Motion(string side) => trait.Reference(side) is { } id ? after.WorldPose(id) * before.WorldPose(id).Inverse() : Pose.Identity;
            var (a, b, at) = (Motion("first"), Motion("second"), before.WorldPose(joint.Id));
            var axis = at.Rotation.Rotate(Vector3D.UnitZ);
            var apart = b.Transform(at.Position) - a.Transform(at.Position);
            switch (trait.Text("kind"))
            {
                case "hinge":
                    Near(default, apart);
                    Near(a.Rotation.Rotate(axis), b.Rotation.Rotate(axis));
                    if (trait.Text("turnRange") == "limited")
                        Assert.InRange(trait.Real("turnStart"), trait.Real("low") - 1e-9, trait.Real("high") + 1e-9);
                    break;
                case "ball":
                    Near(default, apart);
                    var own = after.WorldPose(joint.Id).Rotation;
                    var tilt = Vector3D.Dot(own.Rotate(Vector3D.UnitZ), (own * JointPoser.Lean(trait)).Rotate(Vector3D.UnitZ));
                    if (trait.Text("coneRange") == "limited")
                        Assert.True(tilt >= Math.Cos(trait.Real("cone")) - 1e-9);
                    break;
                default:
                    Near(default, Vector3D.Cross(a.Rotation.Rotate(axis), apart));
                    Near(a.Rotation.Rotate(new(1, 2, 3)), b.Rotation.Rotate(new(1, 2, 3)));
                    if (trait.Text("shiftRange") == "limited")
                        Assert.InRange(trait.Real("shiftStart"), trait.Real("near") - 1e-9, trait.Real("far") + 1e-9);
                    break;
            }
        }
    }

    /// <summary>胴（重い）、上腕、前腕を、肩の玉と、ひじのちょうつがいでつないだもの。</summary>
    private static (Scene Scene, Guid Body, Guid Upper, Guid Fore, Guid Shoulder, Guid Elbow) Arm(double? cone = null, double? bend = null)
    {
        var (s, body) = Box(Scene.Create(SceneScale.Normal), new(0, 0, 1), new(0.4, 0.4, 1));
        (s, var upper) = Box(s, new(0.4, 0, 1.4), new(0.4, 0.1, 0.1));
        (s, var fore) = Box(s, new(0.8, 0, 1.4), new(0.4, 0.1, 0.1));
        (s, var shoulder) = Join(s, "ball", body, upper, new(0.2, 0, 1.4), Vector3D.UnitX, cone);
        (s, var elbow) = Join(s, "hinge", upper, fore, new(0.6, 0, 1.4), Vector3D.UnitY, bend);
        return (s, body, upper, fore, shoulder, elbow);
    }

    /// <summary>ボーンのように、上腕を回すと肩で回り、前腕もそのままの形で付いてくる。胴は動かない。</summary>
    [Fact]
    public void Turning_a_part_swings_everything_beyond_it()
    {
        var (s, body, upper, fore, _, elbow) = Arm();
        var t = Turn(s, upper, Vector3D.UnitY, 40 * degree);
        Whole(s, t);
        Assert.Equal(s.Nodes[body].Pose, t.Nodes[body].Pose);
        var turn = PoseSolverAbout(new(0.2, 0, 1.4), QuaternionD.FromAxisAngle(Vector3D.UnitY, 40 * degree));
        Near(turn.Transform(new(0.4, 0, 1.4)), t.WorldPose(upper).Position);
        Near(turn.Transform(new(0.8, 0, 1.4)), t.WorldPose(fore).Position);
        Near(turn.Transform(new(0.6, 0, 1.4)), t.WorldPose(elbow).Position);
        Assert.Equal(0, Value(t, elbow), 1e-12);
    }

    private static Pose PoseSolverAbout(Vector3D point, QuaternionD turn) => new(point - turn.Rotate(point), turn);

    /// <summary>前腕は、最も近いひじで曲がる。ひじの範囲を越えた分は、肩が回る。</summary>
    [Fact]
    public void Nearest_joint_turns_first_and_stops_at_its_range()
    {
        var (s, body, upper, fore, _, elbow) = Arm(cone: 10 * degree, bend: 45 * degree);
        var t = Turn(s, fore, Vector3D.UnitY, 30 * degree);
        Whole(s, t);
        Assert.Equal(30 * degree, Value(t, elbow), 1e-4);
        Near(s.WorldPose(upper).Position, t.WorldPose(upper).Position, 1e-4);

        t = Turn(s, fore, Vector3D.UnitY, 120 * degree);
        Whole(s, t);
        Assert.Equal(45 * degree, Value(t, elbow), 1e-9);
        Near(QuaternionD.FromAxisAngle(Vector3D.UnitY, 55 * degree).Rotate(Vector3D.UnitX), t.WorldPose(fore).Rotation.Rotate(Vector3D.UnitX), 1e-4);
        Assert.Equal(s.Nodes[body].Pose, t.Nodes[body].Pose);
    }

    /// <summary>手を引くと、腕が曲がって届く。まっすぐ伸びた腕も縮められる。届かない分は、胴ごと付いてくる。</summary>
    [Theory]
    [InlineData(-0.2, 0, 0, true)]
    [InlineData(-0.1, 0.1, 0.25, true)]
    [InlineData(1, 0, 0, false)]
    [InlineData(-0.5, 0.3, 0, true)]
    public void Pulling_a_part_bends_the_joints(double x, double y, double z, bool reached)
    {
        var (s, body, _, fore, _, _) = Arm();
        var t = Move(s, fore, new(x, y, z));
        Whole(s, t);
        Near(s.WorldPose(fore).Position + new Vector3D(x, y, z), t.WorldPose(fore).Position, 1e-6);
        Near(s.WorldPose(body).Position + (reached ? default : new Vector3D(x, y, z)), t.WorldPose(body).Position, 1e-6);
    }

    /// <summary>最も重い物を動かすと、姿勢を変えずに全体が動く。</summary>
    [Fact]
    public void Heaviest_part_carries_the_whole()
    {
        var (s, body, upper, fore, shoulder, _) = Arm();
        s = Turn(s, fore, Vector3D.UnitY, 30 * degree);
        var to = new Pose(new(3, -1, 2), QuaternionD.FromAxisAngle(new(1, 2, 3), 1.1));
        var t = Edit(s, new SceneEdit.SetPose(body, to));
        var motion = to * s.WorldPose(body).Inverse();
        foreach (var id in new[] { body, upper, fore, shoulder })
            Near((motion * s.WorldPose(id)).Transform(new(1, 1, 1)), t.WorldPose(id).Transform(new(1, 1, 1)), 1e-9);
        Whole(s, t);
    }

    [Fact]
    public void Unfixed_joint_leaves_the_other_object_alone()
    {
        var (s, body, upper, fore, shoulder, elbow) = Arm();
        s = Edit(Edit(s, Set(shoulder, "fix", Text("off"))), Set(elbow, "fix", Text("off")));
        var t = Move(s, upper, new(0, 0, 1));
        Assert.All(new[] { body, fore, shoulder, elbow }, id => Assert.Equal(s.Nodes[id], t.Nodes[id]));
        Near(new(0.4, 0, 2.4), t.WorldPose(upper).Position);
    }

    /// <summary>支点に留めた鎖は、届く所までしか動かない。</summary>
    [Fact]
    public void Anchored_chain_stops_where_it_is_taut()
    {
        var s = Scene.Create(SceneScale.Normal);
        var (links, last) = (new List<Guid>(), (Guid?)null);
        for (var i = 0; i < 4; i++)
        {
            (s, var id) = Box(s, new(0, 0, -0.5 - i), new(0.1, 0.1, 1));
            (s, _) = Join(s, "ball", last, id, new(0, 0, -i), Vector3D.UnitZ);
            links.Add(id);
            last = id;
        }
        var t = Move(s, links[3], new(20, 0, 3.5));
        Whole(s, t);
        Near(new(3.5, 0, 0), t.WorldPose(links[3]).Position, 1e-4);
        t = Move(s, links[3], new(1, 1, 2));
        Whole(s, t);
        Near(s.WorldPose(links[3]).Position + new Vector3D(1, 1, 2), t.WorldPose(links[3]).Position, 1e-6);
    }

    /// <summary>台に載った引き出しは、軸に沿って、範囲の端まで動く。</summary>
    [Fact]
    public void Slider_moves_along_its_axis_within_its_range()
    {
        var (s, desk) = Box(Scene.Create(SceneScale.Normal), default, new(1, 1, 1), still: true);
        (s, var drawer) = Box(s, new(0.2, 0, 0), new(0.5, 0.5, 0.2));
        (s, var joint) = Join(s, "slide", desk, drawer, default, Vector3D.UnitX, 0.4);
        var t = Move(s, drawer, new(0.25, 3, -2));
        Whole(s, t);
        Near(new(0.45, 0, 0), t.WorldPose(drawer).Position);
        t = Move(t, drawer, new(5, 0, 0));
        Near(new(0.6, 0, 0), t.WorldPose(drawer).Position);
        Assert.Equal(0.4, Value(t, joint, "shiftStart"), 1e-12);
        t = Edit(t, Set(joint, "shiftStart", Real(-0.1)));
        Near(new(0.1, 0, 0), t.WorldPose(drawer).Position);
        Near(default, t.WorldPose(desk).Position);
        // 台を動かすと、引き出しも付いてくる。
        t = Move(t, desk, new(0, 2, 0));
        Near(new(0.1, 2, 0), t.WorldPose(drawer).Position);
    }

    /// <summary>角度を数で決めると、つないだ物が回る。範囲の外を入れると端で止まり、範囲を狭めれば中へ戻る。</summary>
    [Fact]
    public void Typed_angle_turns_the_joined_object()
    {
        var (s, body, _, fore, _, elbow) = Arm(bend: 60 * degree);
        var t = Edit(s, Set(elbow, "turnStart", Real(50 * degree)));
        Whole(s, t);
        Near(PoseSolverAbout(new(0.6, 0, 1.4), QuaternionD.FromAxisAngle(Vector3D.UnitY, 50 * degree)).Transform(new(0.8, 0, 1.4)), t.WorldPose(fore).Position);
        t = Edit(t, Set(elbow, "turnStart", Real(400 * degree)));
        Assert.Equal(60 * degree, Value(t, elbow), 1e-9);
        t = Edit(t, Set(elbow, "turnStart", Real(400 * degree)));
        Assert.Equal(60 * degree, Value(t, elbow), 1e-9);
        t = Edit(t, Set(elbow, "high", Real(20 * degree)));
        Assert.Equal(20 * degree, Value(t, elbow), 1e-9);
        Near(QuaternionD.FromAxisAngle(Vector3D.UnitY, 20 * degree).Rotate(Vector3D.UnitX), t.WorldPose(fore).Rotation.Rotate(Vector3D.UnitX));
        Assert.Equal(s.Nodes[body].Pose, t.Nodes[body].Pose);
    }

    /// <summary>姿勢を保つモーターは、付けた姿勢を保つ。ほかの角度を目指すモーターは変えない。</summary>
    [Theory]
    [InlineData(0, 30)]
    [InlineData(10, 10)]
    public void Motor_holding_the_pose_holds_the_new_one(double aim, double expected)
    {
        var (s, _, _, fore, _, elbow) = Arm();
        s = Apply(s, Set(elbow, "turnMotor", Text("place")), Set(elbow, "angle", Real(aim * degree)));
        var t = Turn(s, fore, Vector3D.UnitY, 30 * degree);
        Assert.Equal(expected * degree, Value(t, elbow, "angle"), 1e-9);
    }

    /// <summary>四節リンクのように輪になっていても、輪は開かない。</summary>
    [Fact]
    public void Closed_loop_moves_as_a_mechanism()
    {
        var (s, ground) = Box(Scene.Create(SceneScale.Normal), new(0, 0, -0.5), new(4, 1, 1), still: true);
        (s, var left) = Box(s, new(-1, 0, 0.5), new(0.1, 0.1, 1));
        (s, var right) = Box(s, new(1, 0, 0.5), new(0.1, 0.1, 1));
        (s, var top) = Box(s, new(0, 0, 1), new(2, 0.1, 0.1));
        (s, var one) = Join(s, "hinge", ground, left, new(-1, 0, 0), Vector3D.UnitY);
        (s, var two) = Join(s, "hinge", ground, right, new(1, 0, 0), Vector3D.UnitY, 30 * degree);
        (s, _) = Join(s, "hinge", left, top, new(-1, 0, 1), Vector3D.UnitY);
        (s, _) = Join(s, "hinge", right, top, new(1, 0, 1), Vector3D.UnitY);
        var t = Turn(s, left, Vector3D.UnitY, 20 * degree);
        Whole(s, t);
        Assert.Equal(20 * degree, Value(t, two), 1e-6);
        Near(new(Math.Sin(20 * degree), 0, Math.Cos(20 * degree)), t.WorldPose(top).Position, 1e-6);
        // 右の柱の範囲が、左の柱も止める。
        t = Turn(s, left, Vector3D.UnitY, 80 * degree);
        Whole(s, t);
        Assert.InRange(Value(t, one), 25 * degree, 30 * degree + 1e-6);
    }

    /// <summary>「一体」グループの一部を動かすと、グループの全体が動く。グループごと動かすと、つながった外の物も付いてくる。</summary>
    [Fact]
    public void Groups_move_as_bodies()
    {
        var group = Guid.NewGuid();
        var s = Apply(Scene.Create(SceneScale.Normal), new SceneEdit.AddGroup(group, "腕", null), new SceneEdit.SetPose(group, new(new(0, 0, 5), QuaternionD.FromAxisAngle(Vector3D.UnitZ, Math.PI / 2))));
        (s, var a) = Box(s, new(0.5, 0, 0), new(1, 0.1, 0.1), group);
        (s, var b) = Box(s, new(1, 0, 0.2), new(0.1, 0.1, 0.3), group);
        s = Apply(s, new SceneEdit.SetUnified(group, true));
        (s, var post) = Box(s, new(0, -1, 5), new(1, 1, 1));
        (s, var joint) = Join(s, "hinge", post, a, new(0, 0, 5), Vector3D.UnitX);
        var t = Turn(s, b, Vector3D.UnitY, -30 * degree);
        Whole(s, t);
        Assert.Equal(s.Nodes[a].Pose, t.Nodes[a].Pose);
        Assert.Equal(30 * degree, Math.Abs(Value(t, joint)), 1e-6);
        Assert.Equal(s.Nodes[post].Pose, t.Nodes[post].Pose);

        var outer = Guid.NewGuid();
        s = Apply(s, new SceneEdit.Group(outer, "全体", [group, post, joint]));
        t = Edit(s, new SceneEdit.SetPose(outer, new(new(1, 2, 3), QuaternionD.FromAxisAngle(Vector3D.UnitZ, 1))));
        Assert.Equal(s.Nodes[post].Pose, t.Nodes[post].Pose);
        Whole(s, t);
    }

    /// <summary>関節の印を掴んで回すと、支えから遠い側が回る。引くと、付いている物ごと動く。</summary>
    [Fact]
    public void Joint_itself_can_be_grabbed()
    {
        var (s, body, upper, fore, _, elbow) = Arm();
        var t = Turn(s, elbow, Vector3D.UnitY, 0);
        t = Edit(s, new SceneEdit.SetPose(elbow, s.Nodes[elbow].Pose with { Rotation = QuaternionD.FromAxisAngle(Vector3D.UnitY, 25 * degree) * s.Nodes[elbow].Pose.Rotation }));
        Whole(s, t);
        Assert.Equal(25 * degree, Value(t, elbow), 1e-4);
        Near(s.WorldPose(upper).Position, t.WorldPose(upper).Position, 1e-4);
        var aim = new Vector3D(0.2 + 0.4 * Math.Cos(0.5), 0, 1.4 + 0.4 * Math.Sin(0.5));
        t = Edit(s, new SceneEdit.SetPose(elbow, s.Nodes[elbow].Pose with { Position = aim }));
        Whole(s, t);
        Near(aim, t.WorldPose(elbow).Position, 1e-6);
        Assert.Equal(s.Nodes[body].Pose, t.Nodes[body].Pose);

        // 空間に留めた所を動かすと、吊った物が付いてくる。
        (s, var bob) = Box(Scene.Create(SceneScale.Normal), new(0, 0, -1), new(0.2, 0.2, 0.2));
        (s, var hook) = Join(s, "ball", null, bob, default, Vector3D.UnitZ);
        t = Move(s, hook, new(1, 2, 3));
        Near(new(1, 2, 2), t.WorldPose(bob).Position);
        t = Move(s, bob, new(1, 0, 1));
        Near(new(1, 0, 0), t.WorldPose(bob).Position, 1e-5);
    }

    /// <summary>車輪の中心を引いても回らず、車ごと動く。</summary>
    [Fact]
    public void Wheel_pulled_by_its_center_carries_the_car()
    {
        var (s, car) = Box(Scene.Create(SceneScale.Normal), new(0, 0, 0.5), new(2, 1, 0.5));
        (s, var wheel) = Box(s, new(0.7, 0.6, 0.3), new(0.6, 0.1, 0.6));
        (s, var axle) = Join(s, "hinge", car, wheel, new(0.7, 0.6, 0.3001), Vector3D.UnitY);
        var t = Move(s, wheel, new(3, 1, 0));
        Near(new(3, 1, 0.5), t.WorldPose(car).Position);
        Assert.Equal(0, Value(t, axle));
    }

    /// <summary>曲げてから再生しても、範囲は、つないだ時の向きから測る。</summary>
    [Theory]
    [InlineData("hinge")]
    [InlineData("ball")]
    public void Range_is_kept_from_the_joined_pose_when_played(string kind)
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        var (s, wall) = Box(Apply(Scene.Create(SceneScale.Normal), new SceneEdit.SetGravity(new(0, 0, -9.80665))), new(-0.5, 0, 0), new(1, 1, 1), still: true);
        (s, var bar) = Box(s, new(0.5, 0, 0), new(1, 0.1, 0.1));
        (s, var joint) = Join(s, kind, wall, bar, default, kind == "ball" ? Vector3D.UnitX : Vector3D.UnitY, 40 * degree);
        s = Turn(s, bar, Vector3D.UnitY, -25 * degree);
        Whole(s, s);
        using var world = new SceneWorld(s, devices.AcceleratorFor(DeviceRole.Physics), _ => null);
        Assert.Equal(25 * degree, Math.Abs(world.Look().Bodies[joint].Joint!.Value), 1e-6);
        for (var i = 0; i < 180; i++)
            world.Step();
        // 重力で、つないだ向きから 40° 下がった所まで落ちて止まる。
        var end = world.Look().Place(s).WorldPose(bar).Rotation.Rotate(Vector3D.UnitX);
        Assert.Equal(-Math.Sin(40 * degree), end.Z, 1e-3);
    }

    /// <summary>範囲の外から始まる関節は、理由を伝えて止める。</summary>
    [Fact]
    public void Start_outside_the_range_is_refused()
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        var (s, _, _, _, shoulder, elbow) = Arm(bend: 20 * degree);
        s = Apply(s, Set(elbow, "fix", Text("off")), Set(elbow, "turnStart", Real(1)));
        Assert.Contains("範囲の外", Assert.Throws<WorldException>(() => new SceneWorld(s, devices.AcceleratorFor(DeviceRole.Physics), _ => null)).Error.Message.Ja);
    }

    /// <summary>見本のマネキンの、どの部品をどう動かしても、関節が外れず、範囲を越えない。</summary>
    [Fact]
    public void Mannequin_holds_together_in_any_pose()
    {
        var path = Path.Combine(Root(), "scenes", "groups", "mannequin.uniphys-group.json");
        var part = SceneSerializer.LoadGroup(path, out _);
        var s = part with { Nodes = part.Nodes.ToImmutableDictionaryOf(n => n is SceneObject o && o.Trait(TraitKeys.Joint) is { } j ? o with { Traits = o.Traits.Replace(j, j.With("fix", Text("on"))) } : n) };
        // 部品のグループの原点は足元にあるが、手の真ん中を掴んで引ける。骨盤は動かない。
        Guid Named(string name) => s.Nodes.Values.Single(n => n.Name == name).Id;
        var (hand, hips, reach) = (Named("右手"), Named("骨盤"), new Vector3D(0.15, 0, 0.25));
        var raised = Move(s, hand, reach);
        Whole(s, raised);
        Near(s.HandlePoint(hand) + reach, raised.HandlePoint(hand), 1e-5);
        Near(s.HandlePoint(hips), raised.HandlePoint(hips), 1e-9);

        var random = new Random(5);
        var parts = s.Nodes.Values.Where(n => JointPoser.IsFixed(n)).SelectMany(n => new[] { "first", "second" }.Select(k => ((SceneObject)n).Trait(TraitKeys.Joint)!.Reference(k))).OfType<Guid>().Distinct().ToArray();
        for (var i = 0; i < 40; i++)
        {
            var id = parts[random.Next(parts.Length)];
            Vector3D Any() => new(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
            var t = i % 2 == 0 ? Move(s, id, Any()) : Turn(s, id, Any(), 2 * random.NextDouble());
            Whole(s, t);
            s = t;
        }
    }

    private static string Root()
    {
        var at = AppContext.BaseDirectory;
        while (!File.Exists(Path.Combine(at, "UniPhys.slnx")))
            at = Path.GetDirectoryName(at)!;
        return at;
    }
}

file static class Nodes
{
    public static System.Collections.Immutable.ImmutableDictionary<Guid, SceneNode> ToImmutableDictionaryOf(this System.Collections.Immutable.ImmutableDictionary<Guid, SceneNode> nodes, Func<SceneNode, SceneNode> to) =>
        nodes.SetItems(nodes.Select(n => KeyValuePair.Create(n.Key, to(n.Value))));
}
