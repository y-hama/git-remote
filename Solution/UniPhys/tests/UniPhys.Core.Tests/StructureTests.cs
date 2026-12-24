using System.Collections.Immutable;
using UniPhys.Core;

namespace UniPhys.Core.Tests;

public class StructureTests
{
    private static readonly Guid Body = Guid.NewGuid(), A = Guid.NewGuid(), B = Guid.NewGuid(), Id = Guid.NewGuid();

    private static Scene Apply(Scene scene, SceneEdit edit) => SceneEditor.Apply(scene, edit).Scene;

    private static Scene Make()
    {
        var scene = Scene.Create(SceneScale.Normal);
        scene = Apply(scene, new SceneEdit.AddGroup(Body, "体", null));
        foreach (var (id, name) in new[] { (A, "腕"), (B, "足") })
            scene = Apply(scene, new SceneEdit.AddObject(id, name, Body, ["shape", "appearance", "dynamics"]));
        return Apply(scene, new SceneEdit.SetStructure(Body, true));
    }

    private static Scene Expose(Scene scene, string trait, string property, params Guid[] targets) =>
        Apply(scene, new SceneEdit.AddStructureProperty(Body, Id, "項目", trait, property, [.. targets]));

    private static double Density(Scene scene, Guid id) => ((SceneObject)scene.Nodes[id]).Trait("dynamics")!.Real("density");

    private static StructureProperty Property(Scene scene, Guid structure) => Assert.Single(((SceneGroup)scene.Nodes[structure]).Structure!.Properties);

    [Fact]
    public void 同じ値の項目はすべての部品に書き込み後から加えた部品も対象にする()
    {
        var scene = Expose(Make(), "dynamics", "density");
        var added = Guid.NewGuid();
        scene = Apply(scene, new SceneEdit.AddObject(added, "頭", Body, ["shape", "dynamics"]));
        var result = SceneEditor.Apply(scene, new SceneEdit.SetStructureValue(Body, Id, new PropertyValue.Real(500)));
        Assert.True(result.RequiresReset);
        Assert.All([A, B, added], id => Assert.Equal(500, Density(result.Scene, id)));
    }

    [Fact]
    public void 値の違う数値は比を保って倍率で調整する()
    {
        var scene = Apply(Make(), new SceneEdit.SetProperty(B, "dynamics", "density", new PropertyValue.Real(3000)));
        scene = Expose(scene, "dynamics", "density");
        Assert.True(Property(scene, Body).Scaled);
        scene = Apply(scene, new SceneEdit.SetStructureValue(Body, Id, new PropertyValue.Real(2)));
        scene = Apply(scene, new SceneEdit.SetStructureValue(Body, Id, new PropertyValue.Real(0.5)));
        Assert.Equal((500, 1500), (Density(scene, A), Density(scene, B)));
        Assert.Throws<SceneEditException>(() => Apply(scene, new SceneEdit.SetStructureValue(Body, Id, new PropertyValue.Real(0))));
    }

    [Fact]
    public void 部品を外すと指せなくなった項目は消える()
    {
        var scene = Expose(Make(), "dynamics", "density", A);
        Assert.Empty(((SceneGroup)Apply(scene, new SceneEdit.Delete([A])).Nodes[Body]).Structure!.Properties);
        Assert.Empty(((SceneGroup)Apply(scene, new SceneEdit.Move([A], null, 0)).Nodes[Body]).Structure!.Properties);
    }

    [Fact]
    public void 複製と保存と読み込みで対象は写した部品を指す()
    {
        var scene = Expose(Make(), "dynamics", "density", A);
        var copied = Apply(scene, new SceneEdit.Duplicate([Body]));
        var copy = copied.Roots[1];
        Assert.Equal(((SceneGroup)copied.Nodes[copy]).Children[0], Assert.Single(Property(copied, copy).Targets));

        var part = SceneSerializer.DeserializeGroup(SceneSerializer.SerializeGroup(SceneEditor.Extract(scene, Body)));
        var inserted = Guid.NewGuid();
        var loaded = Apply(Scene.Create(SceneScale.Normal), new SceneEdit.InsertGroup(inserted, part, Vector3D.Zero));
        Assert.Equal(((SceneGroup)loaded.Nodes[inserted]).Children[0], Assert.Single(Property(loaded, inserted).Targets));
        Assert.Equal(A, Assert.Single(Property(SceneSerializer.Deserialize(SceneSerializer.Serialize(scene)), Body).Targets));
    }

    [Fact]
    public void クリックはStructureを選び編集中は中の部品を選ぶ()
    {
        var scene = Make();
        Assert.Equal(Body, Structures.SelectionFor(scene, A, null));
        Assert.Equal(A, Structures.SelectionFor(scene, A, Body));
    }

    [Theory]
    [InlineData("mannequin")]
    [InlineData("car")]
    [InlineData("quadruped")]
    public void 見本はStructureで調整できる項目を持つ(string name)
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!Directory.Exists(Path.Combine(folder!.FullName, "scenes")))
            folder = folder.Parent;
        var part = SceneSerializer.LoadGroup(Path.Combine(folder.FullName, "scenes", "groups", $"{name}.uniphys-group.json"), out _);
        var root = (SceneGroup)part.Nodes[part.Roots[0]];
        Assert.Equal(5, root.Structure!.Properties.Length);
        foreach (var p in root.Structure.Properties)
        {
            var value = p.Scaled ? new PropertyValue.Real(1.1) : Structures.Targets(part, root.Id, p).First().Trait(p.Trait)!.Values[p.Property];
            SceneEditor.Apply(part, new SceneEdit.SetStructureValue(root.Id, p.Id, value));
        }
    }
}
