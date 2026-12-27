using System.Text.Json;

namespace UniPhys.Learning;

/// <summary>記録した学習結果1つ。</summary>
/// <param name="File">ファイルの名前。</param>
/// <param name="Round">学習した回数。</param>
/// <param name="Score">前に記録した時からの、1回の判断で得た報酬の平均。大きいほどよい。</param>
/// <param name="Best">一番成績のよいもの。そうでなければ最新。</param>
public sealed record RecordedResult(string File, long Round, double Score, bool Best)
{
    /// <summary>コードの先頭の説明。どの段階の学習かを、一覧で見分ける。</summary>
    public string Title { get; init; } = "";

    /// <summary>コードの1行目がコメントなら、その中身。</summary>
    public static string TitleOf(string code)
    {
        var first = code.TrimStart().Split('\n')[0].Trim();
        return first.StartsWith("//", StringComparison.Ordinal) ? first.TrimStart('/').Trim() : "";
    }
}

/// <summary>
/// 学習中の学習結果の記録。学習を1回実行するごとに1つのフォルダを作り、
/// 最新のものと一番成績のよいものの2つだけを、上書きしながら残す。
/// </summary>
public sealed class LearningRecords(string folder)
{
    public const string Latest = "latest.uniphys-policy.json", BestFile = "best.uniphys-policy.json", Index = "records.json";

    private RecordedResult? best;

    public void Add(LearnedPolicy policy, long round, double score)
    {
        Directory.CreateDirectory(folder);
        var title = RecordedResult.TitleOf(policy.Setup.Code);
        var latest = new RecordedResult(Latest, round, score, false) { Title = title };
        policy.Save(Path.Combine(folder, Latest));
        if (best is null || score > best.Score)
        {
            best = new(BestFile, round, score, true) { Title = title };
            policy.Save(Path.Combine(folder, BestFile));
        }
        var index = Path.Combine(folder, Index);
        File.WriteAllText(index + ".tmp", JsonSerializer.Serialize(new[] { latest, best }));
        File.Move(index + ".tmp", index, true);
    }

    /// <summary>root の下にある記録を、新しい学習から順に返す。読めないフォルダは飛ばす。</summary>
    public static IReadOnlyList<(string Folder, IReadOnlyList<RecordedResult> Results)> List(string root)
    {
        var found = new List<(string, IReadOnlyList<RecordedResult>)>();
        if (!Directory.Exists(root))
            return found;
        foreach (var run in Directory.EnumerateDirectories(root).OrderByDescending(Path.GetFileName, StringComparer.Ordinal))
        {
            try
            {
                if (JsonSerializer.Deserialize<List<RecordedResult>>(File.ReadAllText(Path.Combine(run, Index))) is { } results)
                    found.Add((run, results.Where(r => File.Exists(Path.Combine(run, r.File))).ToList()));
            }
            catch (Exception e) when (e is IOException or UnauthorizedAccessException or JsonException)
            {
            }
        }
        return found;
    }
}
