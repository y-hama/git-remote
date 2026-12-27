using UniPhys.Core;

namespace UniPhys.Core.Tests;

public class CodeNameTests
{
    private static Scene Apply(Scene scene, SceneEdit edit) => SceneEditor.Apply(scene, edit).Scene;

    private static Scene Ball(Scene scene, Guid id, Guid? parent = null) => Apply(scene, new SceneEdit.AddObject(id, "球", parent, ["shape", "dynamics"]));

    [Fact]
    public void 追加すると形から英名が付き複製には次の番号が付く()
    {
        Guid a = Guid.NewGuid(), b = Guid.NewGuid();
        var scene = Ball(Ball(Scene.Create(), a), b);
        Assert.Equal(["Sphere1", "Sphere2"], scene.InTreeOrder().Select(n => n.Code));
        scene = Apply(scene, new SceneEdit.Duplicate([a]));
        Assert.Equal(["Sphere1", "Sphere3", "Sphere2"], scene.InTreeOrder().Select(n => n.Code));
    }

    [Theory]
    [InlineData("1abc")]
    [InlineData("右ひじ")]
    [InlineData("a b")]
    [InlineData("Sphere2")]
    public void 使えない英名と重なる英名は断る(string code)
    {
        var a = Guid.NewGuid();
        var scene = Ball(Ball(Scene.Create(), a), Guid.NewGuid());
        Assert.Equal("code", Assert.Throws<SceneEditException>(() => Apply(scene, new SceneEdit.SetCode(a, code))).Error.Property);
    }

    [Fact]
    public void Structureを2つ置くと中の英名は同じでStructureの英名を先に付けて指す()
    {
        Guid group = Guid.NewGuid(), part = Guid.NewGuid();
        var scene = Ball(Apply(Scene.Create(), new SceneEdit.AddGroup(group, "腕", null)), part, group);
        scene = Apply(Apply(scene, new SceneEdit.SetStructure(group, true)), new SceneEdit.SetCode(group, "Robot1"));
        scene = Apply(Apply(scene, new SceneEdit.SetCode(part, "LeftElbow")), new SceneEdit.Duplicate([group]));
        var names = scene.InTreeOrder().OfType<SceneObject>().Select(o => CodeNames.Full(scene, o.Id)).ToList();
        Assert.Equal(["Robot1.LeftElbow", "Robot2.LeftElbow"], names);
        Assert.Equal([1], CodeNames.Find(names, "Robot2.LeftElbow"));
        Assert.Equal([0, 1], CodeNames.Find(names, "LeftElbow"));
    }

    [Fact]
    public void 英名は保存して読み直しても変わらない()
    {
        var a = Guid.NewGuid();
        var scene = Apply(Ball(Scene.Create(), a), new SceneEdit.SetCode(a, "Head"));
        Assert.Equal("Head", SceneSerializer.Deserialize(SceneSerializer.Serialize(scene)).Nodes[a].Code);
    }
}
