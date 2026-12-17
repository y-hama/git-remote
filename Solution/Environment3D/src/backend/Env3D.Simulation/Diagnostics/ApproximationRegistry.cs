using Env3D.Core.Ids;
using Env3D.Simulation.Control;
using Env3D.Simulation.Modules;

namespace Env3D.Simulation.Diagnostics;

/// <summary>使用中の近似 1 件。</summary>
public sealed class ApproximationEntry(string owner, ModuleId? module, ApproximationDescriptor descriptor)
{
    /// <summary>登録元 (モジュール ID や描画器の名前)。</summary>
    public string Owner { get; } = owner;
    public ModuleId? Module { get; } = module;
    public ApproximationDescriptor Descriptor { get; } = descriptor;
    public ValidityResult LastResult { get; internal set; } = ValidityResult.Ok;
}

/// <summary>
/// 近似の登録先 (設計 01 §7.2)。シミュレーション全体で 1 つ。物理モジュールの近似はコンパイル時に自動登録し、
/// 描画器などは Register で登録する。範囲外になったら Warning を出す (範囲内に戻ったら Info)。
/// </summary>
public sealed class ApproximationRegistry
{
    private readonly DiagnosticsHub _hub;
    private readonly List<ApproximationEntry> _moduleEntries = [];
    private readonly List<ApproximationEntry> _extraEntries = [];

    public ApproximationRegistry(SimulationHost host, DiagnosticsHub hub)
    {
        _hub = hub;
        host.Compiled += h =>
        {
            _moduleEntries.Clear();
            foreach (var m in h.Modules)
            {
                var st = h.State?.Modules.GetValueOrDefault(m.Id);
                foreach (var a in m.Approximations)
                    if (a.InUse is null || a.InUse(st)) _moduleEntries.Add(new ApproximationEntry(m.Id.Value, m.Id, a));
            }
            foreach (var e in _extraEntries) e.LastResult = ValidityResult.Ok;
        };
        host.AfterStep += h =>
        {
            if (h.Step.Value % Math.Max(1, h.MonitorInterval) == 0) Check(h);
        };
    }

    public ApproximationEntry Register(string owner, ApproximationDescriptor d)
    {
        var e = new ApproximationEntry(owner, null, d);
        _extraEntries.Add(e);
        return e;
    }

    public void Unregister(ApproximationEntry e) => _extraEntries.Remove(e);

    /// <summary>UI に常時表示する一覧。</summary>
    public IReadOnlyList<ApproximationEntry> Active => [.. _moduleEntries, .. _extraEntries];

    public void Check(SimulationHost h)
    {
        foreach (var e in Active)
        {
            if (e.Descriptor.Check is null) continue;
            IModuleState? s = e.Module is { } id && h.State!.Modules.TryGetValue(id, out var st) ? st : null;
            var r = e.Descriptor.Check(s);
            if (r.InRange != e.LastResult.InRange)
            {
                if (!r.InRange)
                    _hub.Raise(Severity.Warning, $"approximation:{e.Descriptor.Key}",
                        $"{e.Descriptor.DisplayName} の適用範囲 ({e.Descriptor.ValidityText}) を外れました: {r.Reason}",
                        h.Step, [.. r.Entities ?? Array.Empty<EntityId>()]);
                else
                    _hub.Raise(Severity.Info, $"approximation:{e.Descriptor.Key}", $"{e.Descriptor.DisplayName} の適用範囲に戻りました", h.Step);
            }
            e.LastResult = r;
        }
    }
}
