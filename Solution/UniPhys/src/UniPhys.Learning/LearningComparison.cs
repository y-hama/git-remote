using System.Globalization;

namespace UniPhys.Learning;

/// <summary>学習1回分の記録。</summary>
/// <param name="Round">学習した回数。</param>
/// <param name="Reward">1回の判断で得た報酬の平均。</param>
/// <param name="Ended">1回の判断で、打ち切りの条件で試しが終わった世界の割合。</param>
public readonly record struct HistoryPoint(long Round, double Reward, double Ended);

/// <summary>学習結果を見比べるための、記録の読み書きと、コードの違い。</summary>
public static class LearningComparison
{
    /// <summary>学習の回ごとの記録。学習を1回実行した分のフォルダに置く。</summary>
    public const string History = "history.csv";

    public static void Append(string folder, HistoryPoint point)
    {
        Directory.CreateDirectory(folder);
        File.AppendAllText(Path.Combine(folder, History), string.Create(CultureInfo.InvariantCulture, $"{point.Round},{point.Reward:R},{point.Ended:R}\n"));
    }

    /// <summary>
    /// 記録を読み、多ければ most 点までに区間ごとの平均にまとめる（回は区間の最後）。
    /// 記録が無ければ空。書きかけの行は飛ばす。
    /// </summary>
    public static IReadOnlyList<HistoryPoint> Read(string folder, int most)
    {
        var path = Path.Combine(folder, History);
        var points = new List<HistoryPoint>();
        if (!File.Exists(path))
            return points;
        using var reader = new StreamReader(new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.ReadWrite));
        while (reader.ReadLine() is { } line)
        {
            var cells = line.Split(',');
            if (cells.Length == 3 && long.TryParse(cells[0], CultureInfo.InvariantCulture, out var round)
                && double.TryParse(cells[1], CultureInfo.InvariantCulture, out var reward) && double.TryParse(cells[2], CultureInfo.InvariantCulture, out var ended)
                && double.IsFinite(reward) && double.IsFinite(ended))
                points.Add(new(round, reward, ended));
        }
        if (points.Count <= most)
            return points;
        return [.. Enumerable.Range(0, most).Select(i =>
        {
            var from = (int)((long)i * points.Count / most);
            var part = points.GetRange(from, (int)((long)(i + 1) * points.Count / most) - from);
            return new HistoryPoint(part[^1].Round, part.Average(p => p.Reward), part.Average(p => p.Ended));
        })];
    }

    /// <summary>before から after への違い。消えた行は "- "、加わった行は "+ " で始まる。字下げと空行の違いは数えない。</summary>
    public static IReadOnlyList<string> Difference(string before, string after)
    {
        static string[] Lines(string code) => [.. code.Split('\n').Select(l => l.Trim()).Where(l => l.Length > 0)];
        var (a, b) = (Lines(before), Lines(after));
        // 後ろから数えた、共通する行の最も長い並びの長さ。
        var common = new int[a.Length + 1, b.Length + 1];
        for (var i = a.Length - 1; i >= 0; i--)
            for (var j = b.Length - 1; j >= 0; j--)
                common[i, j] = a[i] == b[j] ? common[i + 1, j + 1] + 1 : Math.Max(common[i + 1, j], common[i, j + 1]);
        var found = new List<string>();
        for (int i = 0, j = 0; i < a.Length || j < b.Length;)
        {
            if (i < a.Length && j < b.Length && a[i] == b[j])
                (i, j) = (i + 1, j + 1);
            else if (i < a.Length && (j == b.Length || common[i + 1, j] >= common[i, j + 1]))
                found.Add("- " + a[i++]);
            else
                found.Add("+ " + b[j++]);
        }
        return found;
    }
}
