using System.Collections.Immutable;

namespace UniPhys.Core.Tests;

public class SceneEditorTests
{
    private static readonly Guid A = Id(1), B = Id(2), G = Id(3), H = Id(4), Cam = Id(5);

    private static Guid Id(int n) => new(n, 0, 0, new byte[8]);

    private static Scene Apply(Scene scene, params SceneEdit[] edits) => SceneEditor.Apply(scene, new SceneEdit.Batch([.. edits])).Scene;

    private static bool RequiresReset(Scene scene, SceneEdit edit) => SceneEditor.Apply(scene, edit).RequiresReset;

    private static ValidationError Error(Scene scene, SceneEdit edit) =>
        Assert.Throws<SceneEditException>(() => SceneEditor.Apply(scene, edit)).Error;

    /// <summary>グループ G の中に A、直下に B とカメラ。</summary>
    private static Scene Sample() => Apply(Scene.Create(SceneScale.Normal),
        new SceneEdit.AddGroup(G, "グループ", null),
        new SceneEdit.AddObject(A, "球体01", G, [TraitKeys.Shape]),
        new SceneEdit.AddObject(B, "直方体01", null, [TraitKeys.Shape]),
        new SceneEdit.AddObject(Cam, "カメラ", null, [TraitKeys.Camera]),
        new SceneEdit.SetPose(G, new(new(1, 2, 3), QuaternionD.FromAxisAngle(Vector3D.UnitZ, Math.PI / 2))),
        new SceneEdit.SetPose(A, new(new(1, 0, 0), QuaternionD.Identity)));

    private static void AssertClose(Vector3D expected, Vector3D actual) => Assert.True((expected - actual).Length < 1e-12, $"{expected} != {actual}");

    [Fact]
    public void Added_lamp_starts_high_above_the_origin()
    {
        var scene = Apply(Scene.Create(SceneScale.Normal),
            new SceneEdit.AddObject(A, "照明01", null, [TraitKeys.Light]),
            new SceneEdit.AddObject(B, "光る球", null, [TraitKeys.Shape, TraitKeys.Light]));
        AssertClose(new(0, 0, 10), scene.Nodes[A].Pose.Position);
        AssertClose(Vector3D.Zero, scene.Nodes[B].Pose.Position);
    }

    [Fact]
    public void Untouched_young_follows_the_deformation()
    {
        var scene = Apply(Sample(), new SceneEdit.AddTrait(A, TraitKeys.Dynamics));
        double Young(Scene s) => ((SceneObject)s.Nodes[A]).Trait(TraitKeys.Dynamics)!.Real("young");
        SceneEdit Model(string value) => new SceneEdit.SetProperty(A, TraitKeys.Dynamics, "model", new PropertyValue.Text(value));
        Assert.Equal(1e11, Young(scene));
        Assert.Equal(1e6, Young(Apply(scene, Model("elastic"))));
        Assert.Equal(1e11, Young(Apply(scene, Model("elastic"), Model("rigid"))));
        var set = Apply(scene, new SceneEdit.SetProperty(A, TraitKeys.Dynamics, "young", new PropertyValue.Real(3e9)));
        Assert.Equal(3e9, Young(Apply(set, Model("elastic"))));
    }

    [Fact]
    public void World_pose_combines_group_and_object() => AssertClose(new(1, 3, 3), Sample().WorldPose(A).Position);

    [Fact]
    public void Move_keeps_world_pose_and_order()
    {
        var scene = Sample();
        var moved = Apply(scene, new SceneEdit.Move([A], null, 1));
        Assert.Equal<Guid[]>([G, A, B, Cam], [.. moved.Roots]);
        Assert.Empty(moved.ChildrenOf(G));
        AssertClose(scene.WorldPose(A).Position, moved.WorldPose(A).Position);
        AssertClose(scene.WorldPose(A).Rotation.Rotate(Vector3D.UnitX), moved.WorldPose(A).Rotation.Rotate(Vector3D.UnitX));
    }

    [Fact]
    public void Move_into_own_descendant_is_rejected()
    {
        var scene = Apply(Sample(), new SceneEdit.AddGroup(H, "内側", G));
        Error(scene, new SceneEdit.Move([G], H, 0));
        Error(scene, new SceneEdit.Move([G], G, 0));
        Error(scene, new SceneEdit.Move([B], A, 0));
    }

    [Fact]
    public void Group_keeps_world_poses_and_position_in_tree()
    {
        var scene = Sample();
        var grouped = Apply(scene, new SceneEdit.Group(H, "新規", [B, Cam]));
        Assert.Equal<Guid[]>([G, H], [.. grouped.Roots]);
        Assert.Equal<Guid[]>([B, Cam], [.. grouped.ChildrenOf(H)]);
        AssertClose(scene.WorldPose(B).Position, grouped.WorldPose(B).Position);
    }

    [Fact]
    public void Duplicate_copies_subtree_with_new_ids_and_numbered_name()
    {
        var scene = Apply(Sample(), new SceneEdit.Duplicate([G, A]), new SceneEdit.Duplicate([B]));
        Assert.Equal(["グループ", "グループ 2", "直方体01", "直方体02", "カメラ"], scene.Roots.Select(id => scene.Nodes[id].Name));
        var child = Assert.Single(scene.ChildrenOf(scene.Roots[1]));
        Assert.NotEqual(A, child);
        Assert.Equal(scene.Roots[1], scene.Nodes[child].Parent);
        AssertClose(scene.WorldPose(A).Position, scene.WorldPose(child).Position);
    }

    [Fact]
    public void Delete_removes_descendants_and_clears_references()
    {
        var scene = Apply(Sample(), new SceneEdit.SetProperty(Cam, TraitKeys.Camera, "target", new PropertyValue.Reference(A)));
        scene = Apply(scene, new SceneEdit.Delete([G]));
        Assert.Equal<Guid[]>([B, Cam], [.. scene.Roots]);
        Assert.False(scene.Nodes.ContainsKey(A));
        Assert.Null(((SceneObject)scene.Nodes[Cam]).Trait(TraitKeys.Camera)!.Reference("target"));
    }

    [Fact]
    public void Outermost_unified_group_moves_as_one()
    {
        var scene = Apply(Sample(), new SceneEdit.AddGroup(H, "外側", null), new SceneEdit.Move([G], H, 0), new SceneEdit.SetUnified(G, true));
        Assert.Equal(G, scene.UnifiedRoot(A));
        Assert.Equal(H, Apply(scene, new SceneEdit.SetUnified(H, true)).UnifiedRoot(A));
        Assert.Null(scene.UnifiedRoot(B));
    }

    [Fact]
    public void Reset_is_required_only_for_physical_changes()
    {
        var scene = Apply(Sample(), new SceneEdit.AddTrait(A, TraitKeys.Appearance), new SceneEdit.AddGroup(H, "一体", null), new SceneEdit.SetUnified(H, true));
        Assert.True(RequiresReset(scene, new SceneEdit.SetPose(A, Pose.Identity)));
        Assert.True(RequiresReset(scene, new SceneEdit.SetPose(G, Pose.Identity)));
        Assert.True(RequiresReset(scene, new SceneEdit.SetProperty(A, TraitKeys.Shape, "radius", new PropertyValue.Real(2))));
        Assert.True(RequiresReset(scene, new SceneEdit.Move([B], H, 0)));
        Assert.True(RequiresReset(scene, new SceneEdit.Delete([G])));
        Assert.False(RequiresReset(scene, new SceneEdit.Move([B], G, 0)));
        Assert.False(RequiresReset(scene, new SceneEdit.SetPose(Cam, Pose.Identity)));
        Assert.False(RequiresReset(scene, new SceneEdit.Rename(A, "別名")));
        Assert.False(RequiresReset(scene, new SceneEdit.SetProperty(A, TraitKeys.Appearance, "color", new PropertyValue.Vector(Vector3D.UnitX))));
    }

    [Fact]
    public void Invalid_values_are_rejected_with_location()
    {
        var scene = Sample();
        var error = Error(scene, new SceneEdit.SetProperty(A, TraitKeys.Shape, "radius", new PropertyValue.Real(0)));
        Assert.Equal((A, "shape.radius"), (error.Node, error.Property));
        Error(scene, new SceneEdit.SetProperty(A, TraitKeys.Shape, "radius", new PropertyValue.Real(double.NaN)));
        Error(scene, new SceneEdit.SetProperty(A, TraitKeys.Shape, "radius", new PropertyValue.Text("1")));
        Error(scene, new SceneEdit.SetProperty(A, TraitKeys.Shape, "kind", new PropertyValue.Text("cube")));
        Error(scene, new SceneEdit.SetScale(A, new(1, 0, 1)));
        Error(scene, new SceneEdit.SetScale(G, Vector3D.One));
        Error(scene, new SceneEdit.AddTrait(A, TraitKeys.Shape));
        Error(scene, new SceneEdit.Rename(A, "  "));
        Error(scene, new SceneEdit.SetProperty(Cam, TraitKeys.Camera, "target", new PropertyValue.Reference(Cam)));
    }

    [Fact]
    public void Torus_radii_are_checked_together()
    {
        var scene = Apply(Sample(), new SceneEdit.SetProperty(A, TraitKeys.Shape, "kind", new PropertyValue.Text("torus")));
        Assert.Equal("shape.minorRadius", Error(scene, new SceneEdit.SetProperty(A, TraitKeys.Shape, "minorRadius", new PropertyValue.Real(0.6))).Property);
    }
}

public class CameraAndRotationTests
{
    [Fact]
    public void Euler_angles_round_trip()
    {
        var random = new Random(3);
        for (var i = 0; i < 200; i++)
        {
            var y = i % 10 == 0 ? Math.PI / 2 : i % 10 == 1 ? -Math.PI / 2 : (random.NextDouble() - 0.5) * 3;
            var q = QuaternionD.FromEuler(new(random.NextDouble() * 6 - 3, y, random.NextDouble() * 6 - 3));
            var r = QuaternionD.FromEuler(q.ToEuler());
            var v = new Vector3D(1, 2, 3);
            Assert.True((q.Rotate(v) - r.Rotate(v)).Length < 1e-6, $"{i}: {q} {r}");
        }
    }

    [Fact]
    public void Walking_moves_along_the_view_without_turning()
    {
        // −Y 側から水平に見ると、前は +Y、右は +X。
        var c = new FreeCamera(Vector3D.Zero, 8, -Math.PI / 2, 0, 1);
        var forward = FreeCameraControl.Walk(c, 0, -50, 100);
        var right = FreeCameraControl.Walk(c, 50, 0, 100);
        var distance = Math.Tan(0.5) * 8;   // 画面の半分に当たる長さ
        Assert.True((forward.Target - new Vector3D(0, distance, 0)).Length < 1e-9);
        Assert.True((right.Target - new Vector3D(distance, 0, 0)).Length < 1e-9);
        Assert.Equal(c, forward with { Target = c.Target });
    }

    [Fact]
    public void Orbit_stops_at_the_poles_and_zoom_is_limited()
    {
        var c = new FreeCamera(Vector3D.Zero, 8, 0, 0, 1);
        Assert.Equal(Math.PI / 2, FreeCameraControl.Orbit(c, 0, 1e6, 100).Elevation);
        Assert.Equal(1e6, FreeCameraControl.Zoom(c, -1e4, SceneScale.Normal).Distance);
        Assert.Equal(c.Distance, FreeCameraControl.Zoom(FreeCameraControl.Zoom(c, 3, SceneScale.Normal), -3, SceneScale.Normal).Distance, 9);
    }
}
