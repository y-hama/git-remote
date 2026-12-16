namespace Env3D.Simulation.Control;

/// <summary>UI からの操作。物理スレッドがステップの先頭で適用する (設計 01 §5.2)。</summary>
public interface ISimCommand
{
    string Type { get; }
    /// <summary>true なら操作履歴に記録する。</summary>
    bool AffectsPhysics { get; }
    void Apply(Modules.SimulationState state, CommandContext ctx);
}

public sealed class CommandContext
{
    public required Modules.ForceAccumulator Accumulated { get; init; }
    public required Modules.IntegrationOwnership Ownership { get; init; }
}

/// <summary>適用済みコマンドの記録先 (実装は S01-T08 の RunLog)。</summary>
public interface ICommandRecorder
{
    void Record(Core.Ids.StepIndex step, ISimCommand command);
}
