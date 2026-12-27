using UniPhys.Core;
using UniPhys.Physics;

namespace UniPhys.Physics.Tests;

public class MeshAssetTests
{
    private static Scene Apply(Scene scene, SceneEdit edit) => SceneEditor.Apply(scene, edit).Scene;

    private static (Scene Scene, Guid Group) Dumbbell()
    {
        var scene = Scene.Create();
        var group = Guid.NewGuid();
        scene = Apply(scene, new SceneEdit.AddGroup(group, "ダンベル", null));
        foreach (var x in new[] { -1.0, 1.0 })
        {
            var id = Guid.NewGuid();
            scene = Apply(scene, new SceneEdit.AddObject(id, "球", group, ["shape", "appearance", "dynamics"]));
            scene = Apply(scene, new SceneEdit.SetPose(id, new(new(x, 0, 0), QuaternionD.Identity)));
        }
        return (scene, group);
    }

    [Theory]
    [InlineData(MeshMethod.Hull)]
    [InlineData(MeshMethod.Outline)]
    [InlineData(MeshMethod.Joined)]
    public void 作ったメッシュは何個でも置けて保存して読み直せる(MeshMethod method)
    {
        var (scene, group) = Dumbbell();
        var (asset, _) = GroupShape.Asset(SceneEditor.Extract(scene, group), method, "ダンベル形", _ => null);
        scene = Apply(scene, new SceneEdit.AddMesh(asset));
        var placed = new[] { Guid.NewGuid(), Guid.NewGuid() };
        foreach (var id in placed)
            scene = Apply(scene, new SceneEdit.InsertGroup(id, scene.Library[0] with { Meshes = scene.Meshes }, default));

        Assert.Equal([$"Group1{method}", $"Group1{method}2"], placed.Select(id => scene.Nodes[id].Code));
        var read = SceneSerializer.Deserialize(SceneSerializer.Serialize(scene));
        var key = ((SceneObject)read.Nodes[placed[0]]).Trait("shape")!.Text("file");
        Assert.True(SceneMeshes.IsKey(key));
        Assert.Equal(scene.Meshes[key].Vertices, read.Meshes[key].Vertices);
        Assert.Equal(scene.Meshes[key].Triangles, read.Meshes[key].Triangles);
        Assert.Single(read.Library);

        // 「追加」から外しても、置いた物と形は残る。
        var removed = Apply(read, new SceneEdit.RemoveMesh(read.Library[0].Roots[0]));
        Assert.Empty(removed.Library);
        Assert.True(SceneSerializer.Deserialize(SceneSerializer.Serialize(removed)).Meshes.ContainsKey(key));
        // グループとして取り出しても、形を持って行く。
        var wrapper = Guid.NewGuid();
        var wrapped = Apply(removed, new SceneEdit.Group(wrapper, "包み", [placed[0]]));
        var part = SceneSerializer.DeserializeGroup(SceneSerializer.SerializeGroup(SceneEditor.Extract(wrapped, wrapper)));
        Assert.True(part.Meshes.ContainsKey(key));
    }
}
