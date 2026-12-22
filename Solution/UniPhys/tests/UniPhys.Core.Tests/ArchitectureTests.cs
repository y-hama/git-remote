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
    [InlineData("UniPhys.Frontend", "UniPhys.Contracts")]
    public void Project_references_only_allowed_projects(string project, string allowed)
    {
        var file = Path.Combine(FindRoot(), "src", project, project + ".csproj");
        var references = XDocument.Load(file).Descendants("ProjectReference")
            .Select(e => Path.GetFileNameWithoutExtension(e.Attribute("Include")!.Value));
        Assert.Empty(references.Except(allowed.Split(',', StringSplitOptions.RemoveEmptyEntries)));
    }

    private static string FindRoot()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !File.Exists(Path.Combine(dir.FullName, "UniPhys.slnx")))
            dir = dir.Parent;
        return dir?.FullName ?? throw new DirectoryNotFoundException("UniPhys.slnx が見つからない");
    }
}
