using Env3D.Core.Ids;

namespace Env3D.Simulation.Diagnostics;

public enum Severity { Info, Notice, Warning, Error }

/// <summary>通知 (設計 01 §7.3)。WebSocket で UI に送る。</summary>
public sealed record DiagnosticsEvent(Severity Severity, string Source, string Message, IReadOnlyList<EntityId> EntityIds, StepIndex Step);

/// <summary>通知の集約先。直近の通知を保持し、購読者に配る。</summary>
public sealed class DiagnosticsHub
{
    private readonly object _gate = new();
    private readonly LinkedList<DiagnosticsEvent> _recent = new();

    public int Capacity { get; set; } = 500;
    public event Action<DiagnosticsEvent>? Raised;

    public void Raise(DiagnosticsEvent e)
    {
        lock (_gate)
        {
            _recent.AddLast(e);
            while (_recent.Count > Capacity) _recent.RemoveFirst();
        }
        Raised?.Invoke(e);
    }

    public void Raise(Severity sev, string source, string message, StepIndex step, params EntityId[] entities)
        => Raise(new DiagnosticsEvent(sev, source, message, entities, step));

    public IReadOnlyList<DiagnosticsEvent> Recent
    {
        get { lock (_gate) return [.. _recent]; }
    }

    public void Clear() { lock (_gate) _recent.Clear(); }
}
