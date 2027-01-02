namespace UniPhys.Core.Tests;

/// <summary>動く物を追う表示。</summary>
public sealed class CameraFollowTests
{
    private static Scene Sample(string name)
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!Directory.Exists(Path.Combine(folder.FullName, "scenes")))
            folder = folder.Parent!;
        return SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", name + ".uniphys.json"), out _);
    }

    /// <summary>注視点は、選択オブジェクトが配置から動いた分だけずれる。追わないシーンではずれない。設定は保存される。</summary>
    [Fact]
    public void The_target_moves_as_far_as_the_followed_body()
    {
        var scene = Sample("ck-fall-air");
        Assert.True(SceneSerializer.Deserialize(SceneSerializer.Serialize(scene)).View.Follow);
        var card = (SceneObject)scene.Nodes.Values.Single(n => n.Name.StartsWith("紙のカード"));
        var shown = scene with { Nodes = scene.Nodes.SetItem(card.Id, card with { Pose = card.Pose with { Position = card.Pose.Position + new Vector3D(0, 0, -5) } }) };
        Assert.Equal(scene.View.FreeCamera.Target.Z - 5, CameraFollow.Apply(scene, shown, card.Id).View.FreeCamera.Target.Z, 9);
        // 何も選んでいない時は、シーンに保存した物を追う。見本は、球でなくカードを追う。
        Assert.Equal(card.Id, SceneSerializer.Deserialize(SceneSerializer.Serialize(scene)).View.FollowTarget);
        Assert.Equal(-5, CameraFollow.Offset(scene, shown, null).Z, 9);
        var still = scene with { View = scene.View with { Follow = false } };
        Assert.Equal(Vector3D.Zero, CameraFollow.Offset(still, shown, card.Id));
    }
}
