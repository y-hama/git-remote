using System.Text.Json;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Rendering;

namespace UniPhys.Learning;

/// <summary>学習の計画の1段階。</summary>
/// <param name="Name">段階の名前。</param>
/// <param name="Setup">学習設定のファイル。計画のファイルからの相対パス。</param>
/// <param name="Rounds">学習する回数。</param>
/// <param name="From">引き継ぐ段階の名前。省くと直前の段階。空なら引き継がない。</param>
/// <param name="Check">
/// 学んだ後の試しだけに使う学習設定のファイル。省くと Setup で試す。見せる値と行動は Setup と同じにし、Done に不合格の条件を書く。
/// </param>
public sealed record PlanStage(string Name, string Setup, int Rounds, string? From = null, string? Check = null);

/// <summary>
/// 学習の計画。学習設定を順に学び、前の段階の学習結果を次の段階の出発点にする。
/// 何を学ぶかはそれぞれの学習設定が決め、計画は順番、回数、引き継ぐ元だけを持つ。
/// </summary>
public sealed record LearningPlan(IReadOnlyList<PlanStage> Stages)
{
    public const string Extension = ".uniphys-plan.json";

    /// <summary>段階ごとの学習設定。Stages と同じ順。</summary>
    public IReadOnlyList<LearningSetup> Setups { get; init; } = [];

    /// <summary>段階ごとの、試しに使う学習設定。Stages と同じ順。</summary>
    public IReadOnlyList<LearningSetup> Checks { get; init; } = [];

    /// <summary>index の段階が引き継ぐ段階の番号。引き継がなければ -1。</summary>
    public int Source(int index) => Stages[index].From switch
    {
        null => index - 1,
        "" => -1,
        var name => Stages.Take(index).Index().Where(s => s.Item.Name == name).Select(s => s.Index).DefaultIfEmpty(-2).Last(),
    };

    /// <summary>計画と、そこで使う学習設定をすべて読む。始める前に、誤りを見つける。</summary>
    /// <exception cref="UserCodeException">計画が正しくないか、学習設定を読めない。</exception>
    public static LearningPlan Load(string path)
    {
        LearningPlan? plan;
        try
        {
            plan = JsonSerializer.Deserialize<LearningPlan>(File.ReadAllText(path), new JsonSerializerOptions(JsonSerializerDefaults.Web));
        }
        catch (Exception e) when (e is JsonException or IOException or UnauthorizedAccessException)
        {
            throw new UserCodeException($"学習の計画を読めません: {e.Message}");
        }
        if (plan?.Stages is not { Count: > 0 } || plan.Stages.Any(s => s is not { Name.Length: > 0, Setup.Length: > 0, Rounds: > 0 }))
            throw new UserCodeException("学習の計画には、name、setup、rounds（1以上）を持つ段階が1つ以上必要です");
        var folder = Path.GetDirectoryName(Path.GetFullPath(path))!;
        var setups = new List<LearningSetup>();
        var checks = new List<LearningSetup>();
        foreach (var (index, stage) in plan.Stages.Index())
        {
            if (plan.Source(index) == -2)
                throw new UserCodeException($"段階「{stage.Name}」の from「{stage.From}」は、前の段階の名前にしてください");
            LearningSetup Read(string file)
            {
                try
                {
                    return SceneSerializer.Load(Path.Combine(folder, file), out _).Learning
                        ?? throw new UserCodeException($"段階「{stage.Name}」の {file} は、学習設定のファイルではありません");
                }
                catch (Exception e) when (e is SceneFormatException or IOException or UnauthorizedAccessException)
                {
                    throw new UserCodeException($"段階「{stage.Name}」の {file} を読めません");
                }
            }
            setups.Add(Read(stage.Setup));
            checks.Add(stage.Check is { Length: > 0 } check ? Read(check) : setups[^1]);
        }
        return plan with { Setups = setups, Checks = checks };
    }
}

/// <summary>
/// 学習の計画を、段階の順に裏で実行する。1つの段階は、普段の学習（<see cref="LearningRun"/>）と同じで、決めた回数で次へ進む。
/// 段階ごとの学習結果は、records の下の別々のフォルダに残る。
/// </summary>
public sealed class PlanRun : IDisposable
{
    private readonly CancellationTokenSource stop = new();
    private readonly Thread thread;
    private volatile string status = "", error = "";

    /// <param name="started">段階の学習を始めるたびに呼ぶ。渡した学習は、受けた側が次の段階の前に ended で返す。</param>
    /// <param name="ended">今の段階の学習を止めて、片付ける。</param>
    public PlanRun(ComputeDevices devices, LearningPlan plan, Func<string, MeshBvh?> meshes, Action moved, string records,
        Action<LearningRun> started, Action ended)
    {
        thread = new(() =>
        {
            try
            {
                var results = new List<LearnedPolicy>();
                foreach (var (index, stage) in plan.Stages.Index())
                {
                    status = $"{index + 1}/{plan.Stages.Count} {stage.Name}";
                    var source = plan.Source(index);
                    ended();
                    var run = new LearningRun(devices, plan.Setups[index], meshes, moved, $"{records}-{index + 1}",
                        from: source < 0 ? null : results[source], limit: stage.Rounds);
                    started(run);
                    while (!run.Finished && run.Progress.Error.Length == 0)
                        if (stop.Token.WaitHandle.WaitOne(200))
                            return;
                    if (run.Progress.Error.Length > 0)
                        return;
                    results.Add(run.Result!);
                }
            }
            catch (Exception e)
            {
                error = e.Message;
                moved();
            }
        })
        { IsBackground = true, Name = "LearningPlan" };
        thread.Start();
    }

    /// <summary>今の段階（番号/数 名前）。</summary>
    public string Status => status;
    /// <summary>段階を始められなかった理由。</summary>
    public string Error => error;
    /// <summary>実行中の段階が無くなったら true。</summary>
    public bool Wait(TimeSpan time) => thread.Join(time);

    public void Dispose()
    {
        stop.Cancel();
        thread.Join();
    }
}
