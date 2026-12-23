using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>シーンの物を関節でつなぎ、動かす（docs/specification/02_scene_model.md の「関節」）。</summary>
public sealed class SceneJointTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    public void Dispose() => devices.Dispose();
    private ILGPU.Runtime.Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    private readonly Dictionary<string, Mesh> files = [];
    private Mesh? Find(string file) => files.GetValueOrDefault(file);

    private static Scene Apply(Scene scene, params SceneEdit[] edits) => SceneEditor.Apply(scene, new SceneEdit.Batch([.. edits])).Scene;
    private static Scene Empty => Apply(Scene.Create(SceneScale.Normal), new SceneEdit.SetGravity(new(0, 0, -9.80665)));

    private static (Scene, Guid) Add(Scene scene, string name, Vector3D at, Guid? parent, string kind, params (string Key, PropertyValue Value)[] shape)
    {
        var id = Guid.NewGuid();
        scene = Apply(scene, [new SceneEdit.AddObject(id, name, parent, [TraitKeys.Shape, TraitKeys.Appearance, TraitKeys.Dynamics]), new SceneEdit.SetPose(id, new(at, QuaternionD.Identity)),
            new SceneEdit.SetProperty(id, TraitKeys.Shape, "kind", new PropertyValue.Text(kind)), .. shape.Select(s => new SceneEdit.SetProperty(id, TraitKeys.Shape, s.Key, s.Value))]);
        return (scene, id);
    }

    private static (Scene, Guid) Box(Scene scene, string name, Vector3D at, Vector3D size, Guid? parent = null) => Add(scene, name, at, parent, "box", ("size", new PropertyValue.Vector(size)));

    private (Scene Scene, SceneObject[] Joints) Join(Scene scene, string kind, params Guid[] ids)
    {
        var (edit, made) = JointPlanner.Connect(scene, ids, kind, "関節", Find);
        scene = Apply(scene, edit);
        return (scene, [.. made.Select(j => (SceneObject)scene.Nodes[j])]);
    }

    private static string Pair(Scene scene, SceneObject joint) =>
        string.Join("-", new[] { "first", "second" }.Select(s => scene.Nodes[joint.Trait(TraitKeys.Joint)!.Reference(s)!.Value].Name).Order(StringComparer.Ordinal));

    private static void Near(Vector3D expected, Vector3D actual, double most = 1e-9) => Assert.InRange((expected - actual).Length, 0, most);
    private static Vector3D Axis(Scene scene, SceneObject joint) => scene.WorldPose(joint.Id).Rotation.Rotate(Vector3D.UnitZ);

    /// <summary>端と端が触れる2本の棒。触れた面の真ん中に、棒に垂直で水平な軸のちょうつがいが付く。</summary>
    [Theory]
    [InlineData(0)]
    [InlineData(0.04)]
    [InlineData(-0.04)]
    public void Two_bars_are_joined_at_the_middle_of_their_ends(double gap)
    {
        var (scene, a) = Box(Empty, "上腕", new(0, 0, 1), new(0.6, 0.1, 0.1));
        (scene, var b) = Box(scene, "前腕", new(0.6 + gap, 0, 1), new(0.6, 0.1, 0.1));
        (scene, var joints) = Join(scene, "hinge", a, b);
        Near(new(0.3 + gap / 2, 0, 1), scene.WorldPose(joints.Single().Id).Position, 1e-3);
        Assert.Equal(1, Math.Abs(Axis(scene, joints[0]).Y), 1e-12);
        (scene, joints) = Join(Apply(scene, new SceneEdit.Delete([joints[0].Id])), "slide", b);
        Near(Vector3D.UnitX, Axis(scene, joints.Single()));
        Assert.Equal(a, joints[0].Trait(TraitKeys.Joint)!.Reference("first"));
    }

    /// <summary>車輪は、自分の軸で回る。</summary>
    [Fact]
    public void Wheel_turns_about_its_own_axle()
    {
        var (scene, _) = Box(Empty, "車体", new(0, 0, 0.5), new(1, 0.4, 0.2));
        (scene, var wheel) = Add(scene, "車輪", new(0.4, 0.25, 0.4), null, "cylinder", ("radius", new PropertyValue.Real(0.2)), ("height", new PropertyValue.Real(0.08)));
        scene = Apply(scene, new SceneEdit.SetPose(wheel, new(new(0.4, 0.25, 0.4), QuaternionD.FromAxisAngle(Vector3D.UnitX, Math.PI / 2))));
        (scene, var joints) = Join(scene, "hinge", wheel);
        Assert.Equal(1, Math.Abs(Axis(scene, joints.Single()).Y), 1e-9);
        var at = scene.WorldPose(joints[0].Id).Position;
        Assert.Equal(0.4, at.X, 1e-9);
        Assert.Equal(0.4, at.Z, 1e-9);
    }

    private static (Scene, Guid) Doll()
    {
        var group = Guid.NewGuid();
        var scene = Apply(Empty, new SceneEdit.AddGroup(group, "人形", null), new SceneEdit.SetPose(group, new(new(0, 0, 0.4), QuaternionD.Identity)));
        (string, Vector3D, Vector3D)[] parts =
        [
            ("胴", new(0, 0, 1.1), new(0.3, 0.2, 0.5)), ("頭", new(0, 0, 1.45), new(0.2, 0.2, 0.2)),
            ("左上腕", new(-0.3, 0, 1.3), new(0.3, 0.1, 0.1)), ("左前腕", new(-0.6, 0, 1.3), new(0.3, 0.1, 0.1)), ("右上腕", new(0.3, 0, 1.3), new(0.3, 0.1, 0.1)), ("右前腕", new(0.6, 0, 1.3), new(0.3, 0.1, 0.1)),
            ("左もも", new(-0.09, 0, 0.675), new(0.12, 0.12, 0.35)), ("左すね", new(-0.09, 0, 0.325), new(0.12, 0.12, 0.35)), ("右もも", new(0.09, 0, 0.675), new(0.12, 0.12, 0.35)), ("右すね", new(0.09, 0, 0.325), new(0.12, 0.12, 0.35)),
        ];
        foreach (var (name, at, size) in parts)
            (scene, _) = Box(scene, name, at, size, group);
        return (scene, group);
    }

    /// <summary>グループを1つ選ぶだけで、隣り合う部品がすべてつながる。</summary>
    [Fact]
    public void Group_is_joined_at_every_neighbor_in_one_step()
    {
        var (scene, group) = Doll();
        (scene, var joints) = Join(scene, "ball", group);
        Assert.Equal(["右すね-右もも", "右もも-胴", "右上腕-右前腕", "右上腕-胴", "左すね-左もも", "左もも-胴", "左上腕-左前腕", "左上腕-胴", "胴-頭"], joints.Select(j => Pair(scene, j)).Order(StringComparer.Ordinal));
        Assert.All(joints, j => Assert.Equal(group, j.Parent));
        Assert.Equal(9, joints.Select(j => j.Name).Distinct().Count());
        var again = Assert.Throws<SceneEditException>(() => Join(scene, "ball", group));
        Assert.Contains("もう", again.Error.Message.Ja);

        // 再生すると、床の上に崩れ落ちるが、つながったままになる。
        (scene, var floor) = Box(scene, "床", new(0, 0, -0.5), new(10, 10, 1));
        scene = Apply(scene, new SceneEdit.SetProperty(floor, TraitKeys.Dynamics, "model", new PropertyValue.Text("fixed")));
        using var world = new SceneWorld(scene, Accelerator, Find);
        for (var i = 0; i < 360; i++)
            world.Step();
        var view = world.Look();
        var shown = view.Place(scene);
        foreach (var j in joints)
            foreach (var side in new[] { "first", "second" })
            {
                var id = j.Trait(TraitKeys.Joint)!.Reference(side)!.Value;
                var from = scene.WorldPose(id).Inverse().Transform(scene.WorldPose(j.Id).Position);
                Near(shown.WorldPose(j.Id).Position, shown.WorldPose(id).Transform(from), 1e-7);
            }
        Assert.InRange(shown.WorldPose(joints[0].Trait(TraitKeys.Joint)!.Reference("first")!.Value).Position.Z, 0, 0.8);
        Assert.InRange(Math.Abs(view.Total.EnergyError), 0, 0.02);
        Assert.InRange(view.Total.MomentumError, 0, 1e-6);
        Assert.InRange(view.Total.AngularMomentumError, 0, 1e-4);
        Assert.Contains(view.Approximations, a => a.Target.Ja.StartsWith("関節（9個）"));
    }

    /// <summary>輪郭メッシュと「一体」グループも、関節でつないで振らせられる。</summary>
    [Fact]
    public void Outline_mesh_and_unified_group_swing_on_joints()
    {
        // L 字の部品を1つのメッシュにする。
        var source = Guid.NewGuid();
        var model = Apply(Scene.Create(SceneScale.Normal), new SceneEdit.AddGroup(source, "L", null));
        (model, _) = Box(model, "縦", new(0, 0, 0), new(0.12, 0.12, 0.6), source);
        (model, _) = Box(model, "横", new(0.15, 0, -0.24), new(0.42, 0.12, 0.12), source);
        files["L"] = GroupShape.Outline(SceneEditor.Extract(model, source), Find).Mesh;
        var top = files["L"].Vertices.Max(v => v.Z);

        var (scene, floor) = Box(Empty, "天井", new(0, 0, 2.05), new(1, 1, 0.1));
        scene = Apply(scene, new SceneEdit.SetProperty(floor, TraitKeys.Dynamics, "model", new PropertyValue.Text("fixed")));
        (scene, var mesh) = Add(scene, "L", new(0, 0, 2 - top), null, "mesh", ("file", new PropertyValue.Text("L")));
        var body = Guid.NewGuid();
        scene = Apply(scene, new SceneEdit.AddGroup(body, "おもり", null), new SceneEdit.SetUnified(body, true));
        var low = 2 - top + files["L"].Vertices.Min(v => v.Z);
        (scene, _) = Box(scene, "棒", new(0.2, 0, low - 0.2), new(0.1, 0.1, 0.4), body);
        (scene, _) = Box(scene, "先", new(0.2, 0, low - 0.45), new(0.3, 0.2, 0.1), body);
        (scene, var first) = Join(scene, "hinge", mesh, floor);
        (scene, var second) = Join(scene, "ball", mesh, body);
        Assert.Equal("L-天井", Pair(scene, first.Single()));
        Assert.InRange(scene.WorldPose(first[0].Id).Position.Z, 1.99, 2.01);
        Near(new(0.2, 0, low), scene.WorldPose(second.Single().Id).Position, 0.03);

        using var world = new SceneWorld(scene, Accelerator, Find);
        for (var i = 0; i < 240; i++)
            world.Step();
        var view = world.Look();
        var shown = view.Place(scene);
        // L は、重心が関節の真下に無いので振れる。関節の点は動かない。
        Near(scene.WorldPose(first[0].Id).Position, shown.WorldPose(mesh).Transform(scene.WorldPose(mesh).Inverse().Transform(scene.WorldPose(first[0].Id).Position)), 1e-7);
        Near(shown.WorldPose(second[0].Id).Position, shown.WorldPose(body).Transform(scene.WorldPose(body).Inverse().Transform(scene.WorldPose(second[0].Id).Position)), 1e-7);
        Assert.True(Math.Abs(view.Bodies[first[0].Id].Joint!.Value) > 0.02);
        Assert.True(view.Bodies[first[0].Id].Joint!.Force > 100);
        Assert.InRange(Math.Abs(view.Total.EnergyError), 0, 0.01);
    }

    /// <summary>弾性の球が、関節でつないだ腕にぶつかって押す。</summary>
    [Fact]
    public void Elastic_ball_pushes_a_jointed_arm()
    {
        var scene = Scene.Create(SceneScale.Normal);
        (scene, var arm) = Box(scene, "腕", new(0, 0, -0.5), new(0.2, 0.4, 1));
        (scene, var ball) = Add(scene, "球", new(-0.45, 0, -0.8), null, "sphere", ("radius", new PropertyValue.Real(0.3)));
        var hinge = Guid.NewGuid();
        scene = Apply(scene, new SceneEdit.SetProperty(ball, TraitKeys.Dynamics, "model", new PropertyValue.Text("elastic")), new SceneEdit.SetProperty(ball, TraitKeys.Dynamics, "velocity", new PropertyValue.Vector(new(3, 0, 0))),
            new SceneEdit.SetProperty(arm, TraitKeys.Dynamics, "model", new PropertyValue.Text("auto")),
            new SceneEdit.AddObject(hinge, "関節", null, [TraitKeys.Joint]), new SceneEdit.SetPose(hinge, new(default, QuaternionD.FromAxisAngle(Vector3D.UnitX, -Math.PI / 2))),
            new SceneEdit.SetProperty(hinge, TraitKeys.Joint, "second", new PropertyValue.Reference(arm)));
        using var world = new SceneWorld(scene, Accelerator, Find, new WorldDetail(5, 20_000));
        while (world.TimeStep * ++steps < 0.12 && steps < 20_000)
            world.Step();
        var view = world.Look();
        Near(default, view.Place(scene).WorldPose(arm).Transform(new(0, 0, 0.5)), 1e-7);
        Assert.InRange(Math.Abs(view.Bodies[hinge].Joint!.Value), 0.05, 1);
        Assert.InRange(view.Total.MomentumError, 0, 0.01);
        Assert.InRange(Math.Abs(view.Total.EnergyError), 0, 0.03);
    }

    private int steps;

    [Fact]
    public void Unusable_joints_are_explained()
    {
        var (scene, a) = Box(Empty, "A", default, Vector3D.One);
        Assert.Contains("ありません", Assert.Throws<SceneEditException>(() => Join(scene, "hinge", a)).Error.Message.Ja);
        (scene, var b) = Box(scene, "B", new(1, 0, 0), Vector3D.One);
        (scene, var joints) = Join(scene, "hinge", a);
        string Reason(Scene s) => Assert.Throws<WorldException>(() => new SceneWorld(s, Accelerator, Find)).Error.Message.Ja;
        Assert.Contains("剛体", Reason(Apply(scene, new SceneEdit.SetProperty(b, TraitKeys.Dynamics, "model", new PropertyValue.Text("elastic")))));
        Assert.Contains("「力学」", Reason(Apply(scene, new SceneEdit.RemoveTrait(b, TraitKeys.Dynamics))));
        var group = Guid.NewGuid();
        Assert.Contains("同じ", Reason(Apply(scene, new SceneEdit.Group(group, "組", [a, b]), new SceneEdit.SetUnified(group, true))));
        Assert.Contains("選んで", Reason(Apply(scene, new SceneEdit.SetProperty(joints[0].Id, TraitKeys.Joint, "first", new PropertyValue.Reference(null)), new SceneEdit.SetProperty(joints[0].Id, TraitKeys.Joint, "second", new PropertyValue.Reference(null)))));
        Assert.Throws<WorldException>(() => SceneJoints.Refuse(scene));
        // ぶつかる設定では、重ねて置けない。
        var over = Apply(scene, new SceneEdit.SetPose(b, new(new(0.8, 0, 0), QuaternionD.Identity)));
        new SceneWorld(over, Accelerator, Find).Dispose();
        Assert.Contains("重なって", Reason(Apply(over, new SceneEdit.SetProperty(joints[0].Id, TraitKeys.Joint, "contact", new PropertyValue.Text("collide")))));
    }

    /// <summary>関節は、つないだ物と一緒に写り、つないだ物を消すと消える。</summary>
    [Fact]
    public void Joints_follow_their_objects_when_copied_or_deleted()
    {
        var (scene, group) = Doll();
        (scene, _) = Join(scene, "ball", group);
        var copied = Apply(scene, new SceneEdit.Duplicate([group]));
        var twin = copied.Roots.Single(r => r != group);
        var own = copied.Subtree(twin).Select(n => n.Id).ToHashSet();
        var joints = copied.Subtree(twin).OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Joint) is not null).ToArray();
        Assert.Equal(9, joints.Length);
        Assert.All(joints, j => Assert.True(own.Contains(j.Trait(TraitKeys.Joint)!.Reference("first")!.Value) && own.Contains(j.Trait(TraitKeys.Joint)!.Reference("second")!.Value)));

        var head = scene.Nodes.Values.Single(n => n.Name == "頭").Id;
        Assert.Equal(scene.Nodes.Count - 2, Apply(scene, new SceneEdit.Delete([head])).Nodes.Count);

        // 外の物とつなぐ関節は、グループのファイルに含めない。
        (scene, _) = Box(scene, "台", new(0, 0, 2.05), new(0.3, 0.3, 0.2));
        (scene, var outside) = Join(scene, "hinge", scene.Nodes.Values.Single(n => n.Name == "台").Id);
        scene = Apply(scene, new SceneEdit.Move([outside.Single().Id], group, 0));
        var part = SceneEditor.Extract(scene, group);
        Assert.False(part.Nodes.ContainsKey(outside[0].Id));
        Assert.Equal(20, SceneSerializer.DeserializeGroup(SceneSerializer.SerializeGroup(part)).Nodes.Count);
    }

    /// <summary>関節のあるグループをメッシュにすると、部分ごとに分かれ、関節の位置、軸、範囲、モーターが残り、元と同じように動く。</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Meshed_group_keeps_its_joints_and_swings_like_the_original(bool hull)
    {
        var group = Guid.NewGuid();
        var turn = QuaternionD.FromAxisAngle(Vector3D.UnitZ, 0.4);
        var scene = Apply(Empty, new SceneEdit.AddGroup(group, "腕", null), new SceneEdit.SetPose(group, new(new(1, 2, 0), turn)));
        (scene, var stand) = Box(scene, "台", new(0, 0, 1), new(0.2, 0.2, 0.2), group);
        (scene, var upper) = Box(scene, "上腕", new(0.4, 0, 1), new(0.6, 0.1, 0.1), group);
        var hand = Guid.NewGuid();
        scene = Apply(scene, new SceneEdit.SetProperty(stand, TraitKeys.Dynamics, "model", new PropertyValue.Text("fixed")), new SceneEdit.AddGroup(hand, "前腕", group), new SceneEdit.SetUnified(hand, true));
        (scene, _) = Box(scene, "骨", new(0.9, 0, 1), new(0.4, 0.1, 0.1), hand);
        (scene, var palm) = Box(scene, "手", new(1.15, 0, 1), new(0.1, 0.2, 0.1), hand);
        (scene, var joints) = Join(scene, "hinge", group);
        Assert.Equal(2, joints.Length);
        var elbow = joints.Single(j => Pair(scene, j).Contains("上腕") && !Pair(scene, j).Contains("台"));
        scene = Apply(scene, new SceneEdit.SetProperty(elbow.Id, TraitKeys.Joint, "turnRange", new PropertyValue.Text("limited")), new SceneEdit.SetProperty(elbow.Id, TraitKeys.Joint, "high", new PropertyValue.Real(0.3)));
        // 関節も「力学」も無い飾りは、触れている上腕に入る。
        (scene, var badge) = Box(scene, "飾り", new(0.4, 0, 1.06), new(0.05, 0.05, 0.02), group);
        scene = Apply(scene, new SceneEdit.RemoveTrait(badge, TraitKeys.Dynamics));

        var (parts, build) = JointedShape.Of(SceneEditor.Extract(scene, group), hull, Find)!.Value;
        Assert.Equal(["台", "上腕", "前腕"], parts.Select(p => p.Node.Name));
        foreach (var p in parts)
            files[p.Node.Name] = p.Mesh;
        var made = SceneSerializer.DeserializeGroup(SceneSerializer.SerializeGroup(build([.. parts.Select(p => p.Node.Name)])));
        Assert.Equal(6, made.Nodes.Count);
        foreach (var j in joints)
        {
            var (before, after) = (scene.WorldPose(j.Id), made.WorldPose(j.Id));
            Near(before.Position, after.Position);
            Near(Axis(scene, j), after.Rotation.Rotate(Vector3D.UnitZ));
        }
        Assert.Equal(0.3, ((SceneObject)made.Nodes[elbow.Id]).Trait(TraitKeys.Joint)!.Real("high"));
        // 密度の違う物を1つにまとめても、質量は変わらない。
        var heavy = JointedShape.Of(SceneEditor.Extract(Apply(scene, new SceneEdit.SetProperty(palm, TraitKeys.Dynamics, "density", new PropertyValue.Real(3000))), group), hull, Find)!.Value.Parts.Single(p => p.Node.Name == "前腕");
        Assert.Equal(0.4 * 0.01 * 1000 + 0.002 * 3000, heavy.Node.Trait(TraitKeys.Dynamics)!.Real("density") * heavy.Mesh.Fill().Volume, 0.02);

        made = Apply(made, new SceneEdit.SetGravity(new(0, 0, -9.80665)));
        using var first = new SceneWorld(scene, Accelerator, Find);
        using var second = new SceneWorld(made, Accelerator, Find);
        for (var i = 0; i < 90; i++)
        {
            first.Step();
            second.Step();
        }
        Assert.Equal(first.TimeStep, second.TimeStep, 1e-12);
        var (a, b) = (first.Look(), second.Look());
        foreach (var j in joints)
            Assert.Equal(a.Bodies[j.Id].Joint!.Value, b.Bodies[j.Id].Joint!.Value, hull ? 0.15 : 0.02);
        Assert.True(Math.Abs(a.Bodies[joints.Single(j => j.Id != elbow.Id).Id].Joint!.Value) > 0.3);
    }

    [Fact]
    public void Group_without_joints_is_still_one_mesh()
    {
        var (scene, group) = Doll();
        Assert.Null(JointedShape.Of(SceneEditor.Extract(scene, group), false, Find));
    }
}
