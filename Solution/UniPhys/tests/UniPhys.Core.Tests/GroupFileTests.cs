namespace UniPhys.Core.Tests;

public class GroupFileTests
{
    private static readonly Guid Outer = Guid.NewGuid(), Group = Guid.NewGuid(), Ball = Guid.NewGuid(), Inside = Guid.NewGuid(), Outside = Guid.NewGuid(), Other = Guid.NewGuid();

    private static Scene Apply(Scene scene, params SceneEdit[] edits) => SceneEditor.Apply(scene, new SceneEdit.Batch([.. edits])).Scene;

    /// <summary>回したグループの中のグループ。中に、球と、2つのカメラ。</summary>
    private static Scene Sample() => Apply(Scene.Create(SceneScale.Normal),
        new SceneEdit.AddGroup(Outer, "外", null),
        new SceneEdit.SetPose(Outer, new(new(1, 2, 3), QuaternionD.FromAxisAngle(Vector3D.UnitZ, 1))),
        new SceneEdit.AddGroup(Group, "ロボット", Outer),
        new SceneEdit.SetPose(Group, new(new(4, 0, 0), QuaternionD.FromAxisAngle(Vector3D.UnitX, 0.5))),
        new SceneEdit.SetUnified(Group, true),
        new SceneEdit.AddObject(Ball, "球", Group, [TraitKeys.Shape, TraitKeys.Dynamics]),
        new SceneEdit.SetPose(Ball, new(new(0, 0, 0.5), QuaternionD.Identity)),
        new SceneEdit.AddObject(Other, "別の物", null, [TraitKeys.Shape]),
        new SceneEdit.AddObject(Inside, "中を見るカメラ", Group, [TraitKeys.Camera]),
        new SceneEdit.SetProperty(Inside, TraitKeys.Camera, "target", new PropertyValue.Reference(Ball)),
        new SceneEdit.AddObject(Outside, "外を見るカメラ", Group, [TraitKeys.Camera]),
        new SceneEdit.SetProperty(Outside, TraitKeys.Camera, "target", new PropertyValue.Reference(Other)));

    private static Scene Saved(Scene scene) => SceneSerializer.DeserializeGroup(SceneSerializer.SerializeGroup(SceneEditor.Extract(scene, Group)));

    private static SceneObject Named(Scene scene, Guid group, string name) => scene.Subtree(group).OfType<SceneObject>().Single(n => n.Name == name);

    [Fact]
    public void Saved_group_can_be_added_to_another_scene_any_number_of_times()
    {
        var original = Sample();
        var part = Saved(original);
        var scene = Scene.Create(SceneScale.Normal);
        Guid[] ids = [Guid.NewGuid(), Guid.NewGuid(), Guid.NewGuid()];
        for (var i = 0; i < ids.Length; i++)
        {
            var result = SceneEditor.Apply(scene, new SceneEdit.InsertGroup(ids[i], part, new(10 * i, 0, 0)));
            Assert.True(result.RequiresReset);
            scene = result.Scene;
        }
        Assert.Equal(12, scene.Nodes.Count);
        Assert.Equal(["ロボット", "ロボット 2", "ロボット 3"], scene.Roots.Select(id => scene.Nodes[id].Name));
        for (var i = 0; i < ids.Length; i++)
        {
            Assert.True(((SceneGroup)scene.Nodes[ids[i]]).Unified);
            var ball = Named(scene, ids[i], "球");
            Assert.Equal(((SceneObject)original.Nodes[Ball]).Traits.Select(t => t.Key), ball.Traits.Select(t => t.Key));
            // 入れ子の中にあった時と同じ、ワールド座標での位置に置く。
            Assert.True((original.WorldPose(Ball).Position + new Vector3D(10 * i, 0, 0) - scene.WorldPose(ball.Id).Position).Length < 1e-12);
            Assert.Equal(ball.Id, Named(scene, ids[i], "中を見るカメラ").Trait(TraitKeys.Camera)!.Reference("target"));
            Assert.Null(Named(scene, ids[i], "外を見るカメラ").Trait(TraitKeys.Camera)!.Reference("target"));
        }
        // 加えたシーンも、そのまま保存と読込ができる。
        Assert.Equal(12, SceneSerializer.Deserialize(SceneSerializer.Serialize(scene)).Nodes.Count);
    }

    [Fact]
    public void Wrong_scale_and_wrong_kinds_of_files_are_rejected()
    {
        var scene = Sample();
        Assert.Throws<SceneEditException>(() => SceneEditor.Extract(scene, Ball));
        Assert.Throws<SceneEditException>(() => SceneEditor.Apply(Scene.Create(SceneScale.Macro), new SceneEdit.InsertGroup(Guid.NewGuid(), Saved(scene), Vector3D.Zero)));
        var group = SceneSerializer.SerializeGroup(SceneEditor.Extract(scene, Group));
        Assert.Contains("シーン", Assert.Throws<SceneFormatException>(() => SceneSerializer.Deserialize(group)).Text.Ja);
        Assert.Contains("グループ", Assert.Throws<SceneFormatException>(() => SceneSerializer.DeserializeGroup(SceneSerializer.Serialize(scene))).Text.Ja);
        Assert.Throws<SceneFormatException>(() => SceneSerializer.DeserializeGroup(group.Replace("\"nodes\"", "\"node\"")));
    }
}
