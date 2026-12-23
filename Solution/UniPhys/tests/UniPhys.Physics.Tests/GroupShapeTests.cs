using UniPhys.Core;

namespace UniPhys.Physics.Tests;

/// <summary>グループの凸包と、読み込んだグループを置く場所。</summary>
public class GroupShapeTests
{
    private static Scene Apply(Scene scene, params SceneEdit[] edits) => SceneEditor.Apply(scene, new SceneEdit.Batch([.. edits])).Scene;

    private static SceneEdit[] Add(Guid id, Guid? group, string kind, Vector3D position, params (string Key, double Value)[] sizes) =>
    [
        new SceneEdit.AddObject(id, kind, group, [TraitKeys.Shape, TraitKeys.Dynamics]),
        new SceneEdit.SetProperty(id, TraitKeys.Shape, "kind", new PropertyValue.Text(kind)),
        .. sizes.Select(s => new SceneEdit.SetProperty(id, TraitKeys.Shape, s.Key, new PropertyValue.Real(s.Value))),
        new SceneEdit.SetPose(id, new(position, QuaternionD.Identity)),
    ];

    /// <summary>X 方向に 3 m 離した、半径 0.5 m の2つの球。グループは回して置く。</summary>
    private static Scene Dumbbell(out Guid group)
    {
        group = Guid.NewGuid();
        return Apply(Scene.Create(SceneScale.Normal), [new SceneEdit.AddGroup(group, "ダンベル", null),
            .. Add(Guid.NewGuid(), group, "sphere", new(-1, 0, 0), ("radius", 0.5)), .. Add(Guid.NewGuid(), group, "sphere", new(2, 0, 0), ("radius", 0.5)),
            new SceneEdit.SetPose(group, new(new(5, 6, 7), QuaternionD.FromAxisAngle(new(1, 1, 0), 0.8)))]);
    }

    [Fact]
    public void Hull_of_two_balls_is_a_capsule_centered_on_its_center_of_mass()
    {
        var scene = Dumbbell(out var group);
        var hull = GroupShape.Hull(SceneEditor.Extract(scene, group), _ => null);
        var (volume, center) = hull.Fill();
        var exact = Math.PI * 0.25 * 3 + 4.0 / 3 * Math.PI * 0.125;
        // 内側に接する多角形なので、わずかに小さい。
        Assert.InRange(volume / exact, 0.99, 1);
        Assert.True(center.Length < 1e-9);
        // グループを回しても、メッシュはグループの軸に沿う。
        Assert.Equal(2, hull.Vertices.Max(v => v.X), 2);
        Assert.Equal(0.5, hull.Vertices.Max(v => v.Z), 2);
    }

    [Fact]
    public void Hull_includes_meshes_and_every_basic_shape()
    {
        var group = Guid.NewGuid();
        var mesh = Guid.NewGuid();
        var scene = Apply(Scene.Create(SceneScale.Normal), [new SceneEdit.AddGroup(group, "全部", null),
            .. Add(Guid.NewGuid(), group, "box", new(0, 0, 0)), .. Add(Guid.NewGuid(), group, "cylinder", new(3, 0, 0)), .. Add(Guid.NewGuid(), group, "cone", new(0, 3, 0)),
            .. Add(Guid.NewGuid(), group, "torus", new(3, 3, 0)), .. Add(mesh, group, "mesh", new(0, 0, 5)), new SceneEdit.SetProperty(mesh, TraitKeys.Shape, "file", new PropertyValue.Text("塔"))]);
        var tower = MeshFile.ParseObj("v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n");
        var hull = GroupShape.Hull(SceneEditor.Extract(scene, group), file => file == "塔" ? tower : null);
        // 上の端はメッシュの頂点、下の端は箱の底。
        Assert.Equal(6.5, hull.Vertices.Max(v => v.Z) - hull.Vertices.Min(v => v.Z), 6);
    }

    [Fact]
    public void Outline_keeps_the_waist_of_a_dumbbell_and_the_hole_of_a_ring()
    {
        var group = Guid.NewGuid();
        var scene = Apply(Scene.Create(SceneScale.Normal), [new SceneEdit.AddGroup(group, "輪と球", null),
            .. Add(Guid.NewGuid(), group, "torus", new(0, 0, 0), ("majorRadius", 1), ("minorRadius", 0.25)), .. Add(Guid.NewGuid(), group, "sphere", new(0, 0, 2), ("radius", 0.5)),
            new SceneEdit.SetPose(group, new(new(5, 6, 7), QuaternionD.FromAxisAngle(new(1, 1, 0), 0.8)))]);
        var (mesh, thin) = GroupShape.Outline(SceneEditor.Extract(scene, group), _ => null);
        Assert.Empty(thin);
        var exact = 2 * Math.PI * Math.PI * 0.0625 + 4.0 / 3 * Math.PI * 0.125;
        Assert.InRange(mesh.Fill().Volume / exact, 0.98, 1);
        Assert.True(mesh.Fill().Center.Length < 1e-9);
        // 離れた球（2）と、穴の開いた輪（0）の、頂点 − 辺 + 面の和。
        Assert.Equal(2, mesh.Vertices.Length - mesh.Triangles.Length / 2);
    }

    [Fact]
    public void Joined_mesh_connects_subgroups_along_joints()
    {
        // 左の部品は、接する2つの球のグループ。右の球とは、関節でつながる。
        Guid group = Guid.NewGuid(), pair = Guid.NewGuid(), left = Guid.NewGuid(), right = Guid.NewGuid(), joint = Guid.NewGuid();
        var scene = Apply(Scene.Create(SceneScale.Normal), [new SceneEdit.AddGroup(group, "腕", null), new SceneEdit.AddGroup(pair, "左", group),
            .. Add(left, pair, "sphere", new(0, 0, 0), ("radius", 0.5)), .. Add(Guid.NewGuid(), pair, "sphere", new(0, 0.9, 0), ("radius", 0.5)), .. Add(right, group, "sphere", new(1.3, 0, 0), ("radius", 0.5)),
            new SceneEdit.AddObject(joint, "関節", group, [TraitKeys.Joint]),
            new SceneEdit.SetProperty(joint, TraitKeys.Joint, "first", new PropertyValue.Reference(left)), new SceneEdit.SetProperty(joint, TraitKeys.Joint, "second", new PropertyValue.Reference(right))]);
        var part = SceneEditor.Extract(scene, group);
        var (mesh, thin) = GroupShape.Joined(part, _ => null);
        Assert.Empty(thin);
        Assert.Equal(2, mesh.Vertices.Length - mesh.Triangles.Length / 2);
        Assert.True(mesh.Fill().Center.Length < 1e-9);
        var volume = mesh.Fill().Volume;
        Assert.InRange(volume, 1.02 * GroupShape.Outline(part, _ => null).Mesh.Fill().Volume, 0.95 * GroupShape.Hull(part, _ => null).Fill().Volume);
    }

    [Fact]
    public void Outline_warns_about_parts_thinner_than_the_grid()
    {
        Guid group = Guid.NewGuid(), foil = Guid.NewGuid();
        var scene = Apply(Scene.Create(SceneScale.Normal), [new SceneEdit.AddGroup(group, "箔", null), .. Add(Guid.NewGuid(), group, "box", new(0, 0, 0)), .. Add(foil, group, "box", new(3, 0, 0)),
            new SceneEdit.SetProperty(foil, TraitKeys.Shape, "size", new PropertyValue.Vector(new(1, 1, 1e-4))), new SceneEdit.Rename(foil, "薄い箔")]);
        Assert.Equal(["薄い箔"], GroupShape.Outline(SceneEditor.Extract(scene, group), _ => null).Thin);
    }

    [Fact]
    public void Group_without_shapes_has_no_hull()
    {
        var group = Guid.NewGuid();
        var scene = Apply(Scene.Create(SceneScale.Normal), new SceneEdit.AddGroup(group, "空", null), new SceneEdit.AddObject(Guid.NewGuid(), "カメラ", group, [TraitKeys.Camera]));
        var part = SceneEditor.Extract(scene, group);
        Assert.Contains("形", Assert.Throws<MeshFormatException>(() => GroupShape.Hull(part, _ => null)).Text.Ja);
        Assert.Throws<MeshFormatException>(() => GroupShape.Outline(part, _ => null));
        Assert.Throws<MeshFormatException>(() => GroupShape.Joined(part, _ => null));
        Assert.Equal(Vector3D.Zero, GroupShape.FreePlace(scene, part, _ => null));
    }

    [Fact]
    public void Copies_are_placed_side_by_side_on_the_floor()
    {
        Guid group = Guid.NewGuid(), floor = Guid.NewGuid();
        var scene = Apply(Scene.Create(SceneScale.Normal), [new SceneEdit.AddGroup(group, "柱", null), .. Add(Guid.NewGuid(), group, "box", new(0, 0, 0.5))]);
        var part = SceneEditor.Extract(scene, group);
        // 床にわずかに沈んでいても、床の外へは動かさない。
        scene = Apply(Scene.Create(SceneScale.Normal), [.. Add(floor, null, "box", new(0, 0, -0.49)),
            new SceneEdit.SetProperty(floor, TraitKeys.Shape, "size", new PropertyValue.Vector(new(20, 20, 1))), new SceneEdit.SetProperty(floor, TraitKeys.Dynamics, "model", new PropertyValue.Text("fixed"))]);
        var places = new List<double>();
        for (var i = 0; i < 3; i++)
        {
            var offset = GroupShape.FreePlace(scene, part, _ => null);
            places.Add(offset.X);
            scene = Apply(scene, new SceneEdit.InsertGroup(Guid.NewGuid(), part, offset));
        }
        Assert.Equal([0, 1.1, 2.2], places.Select(x => Math.Round(x, 9)));
    }
}
