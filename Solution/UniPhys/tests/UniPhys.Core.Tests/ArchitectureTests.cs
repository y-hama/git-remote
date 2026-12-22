using System.Xml.Linq;

namespace UniPhys.Core.Tests;

/// <summary>プロジェクト間の依存規則（docs/specification/01_architecture.md）を守っているかを確かめる。</summary>
public class ArchitectureTests
{
    [Theory]
    [InlineData("UniPhys.Contracts", "")]
    [InlineData("UniPhys.Core", "")]
    [InlineData("UniPhys.Compute", "")]
    [InlineData("UniPhys.Rendering", "UniPhys.Core,UniPhys.Compute")]
    [InlineData("UniPhys.Physics.Common", "UniPhys.Core,UniPhys.Compute")]
    [InlineData("UniPhys.Physics.Continuum", "UniPhys.Physics.Common,UniPhys.Physics.Fields")]
    [InlineData("UniPhys.Physics.Micro", "UniPhys.Physics.Common")]
    [InlineData("UniPhys.Physics.Fields", "UniPhys.Physics.Common")]
    [InlineData("UniPhys.Physics.Validation", "UniPhys.Physics.Common,UniPhys.Physics.Fields,UniPhys.Physics.Micro")]
    [InlineData("UniPhys.Recording", "UniPhys.Core")]
    [InlineData("UniPhys.Frontend", "UniPhys.Contracts")]
    public void Project_references_only_allowed_projects(string project, string allowed)
    {
        var file = Path.Combine(FindRoot(), "src", project, project + ".csproj");
        var references = XDocument.Load(file).Descendants("ProjectReference")
            .Select(e => Path.GetFileNameWithoutExtension(e.Attribute("Include")!.Value));
        Assert.Empty(references.Except(allowed.Split(',', StringSplitOptions.RemoveEmptyEntries)));
    }

    [Fact]
    public void Project_md_lists_exactly_the_existing_projects()
    {
        var root = FindRoot();
        var text = File.ReadAllText(Path.Combine(root, "docs", "Project.md"));
        var from = text.IndexOf("### 6.3 ", StringComparison.Ordinal);
        var written = text[from..text.IndexOf("今後作成:", from, StringComparison.Ordinal)].Split('\n')
            .Select(l => l.TrimStart()).Where(l => l.StartsWith("UniPhys.")).Select(l => l[..l.IndexOf('/')]).Order();
        var actual = new[] { "src", "tests" }.SelectMany(d => Directory.GetFiles(Path.Combine(root, d), "*.csproj", SearchOption.AllDirectories))
            .Select(f => Path.GetFileNameWithoutExtension(f)).Order();
        Assert.Equal(actual, written);
    }

    private static string FindRoot()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !File.Exists(Path.Combine(dir.FullName, "UniPhys.slnx")))
            dir = dir.Parent;
        return dir?.FullName ?? throw new DirectoryNotFoundException("UniPhys.slnx が見つからない");
    }
}
