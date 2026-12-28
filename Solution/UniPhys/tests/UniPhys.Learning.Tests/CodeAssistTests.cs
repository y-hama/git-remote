using System.Text.Json;

namespace UniPhys.Learning.Tests;

public sealed class CodeAssistTests
{
    private static readonly UnitNames names = new(["胴体"], ["右ひじ"], ["左目"]);

    /// <summary>| の位置で尋ねる。</summary>
    private static string Ask(string kind, string marked, string text = "")
    {
        var at = marked.IndexOf('|');
        var answer = CodeAssist.Answer(kind, at < 0 ? marked : marked.Remove(at, 1), Math.Max(0, at), text, names);
        // 日本語をそのまま比べられるようにする。
        return System.Text.RegularExpressions.Regex.Unescape(answer);
    }

    private static int Count(string json) => JsonDocument.Parse(CodeAssist.Answer("check", json, 0, "", names)).RootElement.EnumerateArray().Count(d => d.GetProperty("error").GetBoolean());

    [Theory]
    [InlineData("static float Reward(Unit u) => u.|", "\"Body\"")]
    [InlineData("static float Reward(Unit u) => u.Body(\"胴体\").|", "\"Position\"")]
    [InlineData("static float Reward(Unit u) => u.Body(\"|\")", "\"胴体\"")]
    [InlineData("static void Setup(Setup s) { s.Angle(\"|", "\"右ひじ\"")]
    [InlineData("static float Reward(Unit u) { var near = 1f; return ne|; }", "\"near\"")]
    public void 入力候補を出す(string code, string expected) => Assert.Contains(expected, Ask("complete", code));

    [Fact]
    public void 学習の流れと_カーソルの先の名前を返す()
    {
        var flow = JsonDocument.Parse(CodeAssist.Answer("flow", "static void Setup(Setup s) { }\nstatic float Reward(Unit u) => 0;", 0, "", names)).RootElement;
        Assert.Equal(["Setup", "Commands", "Setup", "See", "Observe", "Reward", "Done"], flow.EnumerateArray().Select(s => s.GetProperty("name").GetString()!));
        Assert.Equal(-1, flow[4].GetProperty("start").GetInt32());
        var at = Ask("at", "static float Reward(Unit me) => me.Body(\"胴|体\").Position.Z;");
        Assert.Contains("\"name\":\"胴体\"", at);
        Assert.Contains("\"parameter\":\"me\"", at);
    }

    [Fact]
    public void 引数と説明を出す()
    {
        var answer = Ask("signature", "static void Image(Pixels p, ref Features f) { p.Find(1, |");
        Assert.Contains("tolerance", answer);
        Assert.Contains("\"activeParameter\":1", answer);
        Assert.Contains("色が近い画素の重心", answer);
        Assert.Contains("名前の物", Ask("hover", "static float Reward(Unit u) => u.Bo|dy(\"胴体\").Position.Z;"));
    }

    [Fact]
    public void 間違いを示す()
    {
        Assert.Equal(0, Count(UserCode.Template));
        Assert.Contains("「無い」という物がありません", Ask("check", "static float Reward(Unit u) => u.Body(\"無い\").Position.Z;"));
        Assert.Equal(1, Count("static float Reward(Unit u) => nothing;"));
        Assert.Contains("配列やクラス", Ask("check", "static float Reward(Unit u) => new float[2][0];"));
    }

    [Fact]
    public void 名前を変え_整形する()
    {
        Assert.Equal(2, JsonDocument.Parse(Ask("rename", "static float Reward(Unit u) { var a| = 1f; return a; }", "b")).RootElement.GetArrayLength());
        Assert.Equal("static float Reward(Unit u)\n{\n    return 0;\n}", JsonDocument.Parse(CodeAssist.Answer("format", "static float Reward(Unit u){\nreturn   0;\n}", 0, "", names)).RootElement.GetString());
    }
}
