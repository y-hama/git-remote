namespace Env3D.Simulation.Control;

/// <summary>UI からの操作。物理スレッドがステップの先頭で適用する (設計 01 §5.2)。</summary>
public interface ISimCommand
{
    string Type { get; }
    /// <summary>true なら操作履歴に記録する。</summary>
    bool AffectsPhysics { get; }
    void Apply(Modules.SimulationState state, CommandContext ctx);
    /// <summary>操作履歴に書く中身 (AffectsPhysics のコマンドのみ使う)。CommandFactory で復元できる形にする。</summary>
    System.Text.Json.JsonElement SerializePayload();
}

/// <summary>操作履歴からコマンドを復元する (type → 生成関数)。各モジュールが自分のコマンドを登録する。</summary>
public sealed class CommandFactory
{
    private readonly Dictionary<string, Func<System.Text.Json.JsonElement, ISimCommand>> _factories = [];

    public void Register(string type, Func<System.Text.Json.JsonElement, ISimCommand> create) => _factories[type] = create;

    /// <summary>モジュールが持つコマンドをすべて登録したもの。</summary>
    public static CommandFactory FromModules(IEnumerable<Modules.IPhysicsModule> modules)
    {
        var f = new CommandFactory();
        foreach (var m in modules)
            foreach (var h in m.CommandHandlers) f.Register(h.CommandType, h.Create);
        return f;
    }

    public bool Has(string type) => _factories.ContainsKey(type);

    public ISimCommand Create(string type, System.Text.Json.JsonElement payload)
        => _factories.TryGetValue(type, out var f) ? f(payload)
            : throw new InvalidOperationException($"操作履歴のコマンド {type} を復元できません (未登録)");
}

public sealed class CommandContext
{
    public required Modules.ForceAccumulator Accumulated { get; init; }
    public required Modules.IntegrationOwnership Ownership { get; init; }
}

/// <summary>適用済みコマンドの記録先 (実装は S01-T08 の RunLog)。</summary>
public interface ICommandRecorder
{
    /// <summary>time はコマンドを適用したステップの開始時刻 (精密再計算で刻みが違っても同じ時刻に適用するため)。</summary>
    void Record(Core.Ids.StepIndex step, double time, ISimCommand command);
}
