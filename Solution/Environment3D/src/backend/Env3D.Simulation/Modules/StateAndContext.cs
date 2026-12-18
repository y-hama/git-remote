using Env3D.Compute;
using Env3D.Core.Ids;

namespace Env3D.Simulation.Modules;

/// <summary>EntityId ⇔ 各モジュール配列の添字。</summary>
public sealed class EntityIndexMap
{
    private readonly Dictionary<(ModuleId, EntityId), int> _index = [];

    public void Rebuild(IEnumerable<IModuleState> states)
    {
        _index.Clear();
        foreach (var s in states)
            for (int i = 0; i < s.Entities.Count; i++) _index[(s.Module, s.Entities[i])] = i;
    }

    public bool TryGet(ModuleId m, EntityId e, out int index) => _index.TryGetValue((m, e), out index);
}

/// <summary>計算中の世界。設計 01 §3.2。</summary>
public sealed class SimulationState : IDisposable
{
    public StepIndex Step { get; set; }
    public double Time { get; set; }
    public SortedDictionary<ModuleId, IModuleState> Modules { get; } = [];
    public EntityIndexMap Index { get; } = new();

    public void Dispose()
    {
        foreach (var s in Modules.Values) s.Dispose();
        Modules.Clear();
    }
}

/// <summary>Step に渡す情報。他モジュールの状態は読み取りのみ。</summary>
public sealed class StepContext
{
    public double Dt { get; internal set; }
    public StepIndex Step { get; internal set; }
    public double Time { get; internal set; }
    public required SimulationState State { get; init; }
    public required ForceRegistry Forces { get; init; }
    public required ForceAccumulator Accumulated { get; init; }
    public required IntegrationOwnership Ownership { get; init; }
    public ComputeDevice? Device { get; init; }
    /// <summary>環境 (一様重力など、S13-T07)。環境モジュールのない構成では null。</summary>
    public IEnvironmentState? Environment => State.Modules.TryGetValue(EnvironmentModule.ModuleIdValue, out var s) ? s as IEnvironmentState : null;
}
