using System.Text.Json;
using Env3D.Core.Ids;
using Env3D.Core.Scene;
using Env3D.Simulation.Control;

namespace Env3D.Simulation.Persistence;

/// <summary>Time は適用したステップの開始時刻 (古い記録にはない)。</summary>
public sealed record RunLogEntry(long Step, string Type, JsonElement Payload, double? Time = null);

/// <summary>1 回の実行 (Reset から次の Reset まで)。設計 01 §8.1。</summary>
public sealed class Run
{
    /// <summary>初期シーン (JSON)。</summary>
    public required string SceneJson { get; init; }
    public List<RunLogEntry> Commands { get; init; } = [];
}

/// <summary>
/// 操作履歴。物理に影響するコマンドを (StepIndex, コマンド) で記録する。
/// ホストのコンパイル (Load/Reset/CommitEdit) で新しい Run を始める。
/// </summary>
public sealed class RunLog : ICommandRecorder
{
    private readonly object _gate = new();

    public RunLog(SimulationHost host)
    {
        host.Recorder = this;
        host.Compiled += h => Start(SceneSerializer.Serialize(h.CurrentScene!));
    }

    public Run? Current { get; private set; }

    public void Start(string sceneJson)
    {
        lock (_gate) Current = new Run { SceneJson = sceneJson };
    }

    /// <summary>スナップショットから戻した Run を続ける。</summary>
    public void Resume(Run run)
    {
        lock (_gate) Current = run;
    }

    public void Record(StepIndex step, double time, ISimCommand command)
    {
        lock (_gate) Current?.Commands.Add(new RunLogEntry(step.Value, command.Type, command.SerializePayload().Clone(), time));
    }

    /// <summary>複製 (保存用)。</summary>
    public Run? Snapshot()
    {
        lock (_gate) return Current is null ? null : new Run { SceneJson = Current.SceneJson, Commands = [.. Current.Commands] };
    }

    /// <summary>
    /// Run を頭から再生して、指定ステップまで進める。コマンドは記録されたステップの先頭で適用される。
    /// 同じ設定なら記録時とビット単位で同じ状態になる (決定的計算が前提)。
    /// </summary>
    public static void Replay(SimulationHost host, Run run, CommandFactory factory, long untilStep)
    {
        host.Load(SceneSerializer.Deserialize(run.SceneJson));
        int next = 0;
        while (host.Step.Value < untilStep && host.Status != SimStatus.Faulted)
        {
            while (next < run.Commands.Count && run.Commands[next].Step == host.Step.Value)
            {
                var c = run.Commands[next++];
                host.Enqueue(factory.Create(c.Type, c.Payload));
            }
            if (next < run.Commands.Count && run.Commands[next].Step < host.Step.Value)
                throw new InvalidOperationException($"操作履歴の順序が不正です (ステップ {run.Commands[next].Step})");
            host.StepFrames(1);
        }
    }
}
