using System.Text.RegularExpressions;
using System.Xml.Linq;

namespace MulDimen.Core.Tests;

/// <summary>フォルダと文書の決まり（Project.md §6.3、D-03）が守られていることを確かめる。</summary>
public class RepositoryRulesTests
{
    private static readonly string Root = FindRoot();

    [Fact]
    public void Root_has_only_the_allowed_files()
    {
        string[] allowed =
        [
            ".gitattributes", ".gitignore", "MulDimen.slnx", "MulDimen.code-workspace",
            "build.bat", "run.bat", "CLAUDE.md", "README.md",
        ];
        // *.user は Git で無視している、Visual Studio の個人用の設定。
        var extra = Directory.GetFiles(Root).Select(f => Path.GetFileName(f)!)
            .Where(f => !f.EndsWith(".user", StringComparison.Ordinal)).Except(allowed);
        Assert.Empty(extra);
    }

    [Fact]
    public void Projects_on_disk_are_in_the_solution()
    {
        var listed = XDocument.Load(Path.Combine(Root, "MulDimen.slnx"))
            .Descendants("Project").Select(p => Path.GetFileNameWithoutExtension(p.Attribute("Path")!.Value));
        Assert.Equal(ProjectsOnDisk(), listed.Order(StringComparer.Ordinal));
    }

    [Fact]
    public void Projects_on_disk_match_the_created_list_in_Project_md()
    {
        var text = File.ReadAllText(Path.Combine(Root, "docs", "Project.md"));
        var created = Regex.Match(text, @"### 6\.3 .*?作成済み:\s*```text(.*?)```", RegexOptions.Singleline);
        Assert.True(created.Success, "Project.md §6.3 の「作成済み」の一覧が見つからない");
        var listed = Regex.Matches(created.Groups[1].Value, @"^  (MulDimen\.[\w.]+)/", RegexOptions.Multiline)
            .Select(m => m.Groups[1].Value);
        Assert.Equal(ProjectsOnDisk(), listed.Order(StringComparer.Ordinal));
    }

    private static IEnumerable<string> ProjectsOnDisk() =>
        new[] { "src", "tests" }
            .SelectMany(d => Directory.GetFiles(Path.Combine(Root, d), "*.csproj", SearchOption.AllDirectories))
            .Select(f => Path.GetFileNameWithoutExtension(f))
            .Order(StringComparer.Ordinal);

    private static string FindRoot()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null && !File.Exists(Path.Combine(dir.FullName, "MulDimen.slnx")))
        {
            dir = dir.Parent;
        }
        return dir?.FullName ?? throw new InvalidOperationException("MulDimen.slnx が見つからない");
    }
}
