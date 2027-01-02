namespace UniPhys.Core.Tests;

public class SampleTests
{
    /// <summary>見本の剛体と動かない物に、ゴム並みのヤング率を残さない（D-233）。材質にゴムを選んだ物は、そのゴムの値でよい。</summary>
    [Fact]
    public void Rigid_samples_are_not_as_soft_as_rubber()
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!Directory.Exists(Path.Combine(folder.FullName, "scenes")))
            folder = folder.Parent!;
        var files = Directory.GetFiles(Path.Combine(folder.FullName, "scenes"), "*.uniphys.json");
        Assert.NotEmpty(files);
        var soft = new List<string>();
        foreach (var file in files)
            foreach (var node in SceneSerializer.Load(file, out _).Nodes.Values.OfType<SceneObject>())
                if (node.Trait(TraitKeys.Dynamics) is { } d && d.Text("model") is "rigid" or "fixed" && d.Real("young") < 1e9 && d.Text("material") != "rubber")
                    soft.Add($"{Path.GetFileName(file)}: {node.Name}");
        Assert.Empty(soft);
    }
}
