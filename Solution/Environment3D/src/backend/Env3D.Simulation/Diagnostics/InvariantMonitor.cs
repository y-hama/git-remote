using System.Globalization;
using Env3D.Core.Ids;
using Env3D.Simulation.Control;
using Env3D.Simulation.Modules;

namespace Env3D.Simulation.Diagnostics;

/// <summary>監視量 1 つの記録。</summary>
public sealed class InvariantTrack(ModuleId module, IInvariant invariant, int historyLength)
{
    private readonly (long Step, double Error)[] _ring = new (long, double)[historyLength];
    private int _count, _head;

    public ModuleId Module { get; } = module;
    public IInvariant Invariant { get; } = invariant;
    public double Baseline { get; internal set; }
    public double LastValue { get; internal set; }
    public double LastError { get; internal set; }
    public double MaxError { get; internal set; }
    public Severity Level { get; internal set; } = Severity.Info;
    /// <summary>直近の評価で対象だったか (IInvariant.IsApplicable)。</summary>
    public bool Applicable { get; internal set; } = true;

    internal void Push(long step, double err)
    {
        _ring[_head] = (step, err);
        _head = (_head + 1) % _ring.Length;
        if (_count < _ring.Length) _count++;
    }

    /// <summary>直近の (ステップ, 相対誤差)。古い順。UI のグラフ用。</summary>
    public IReadOnlyList<(long Step, double Error)> History
    {
        get
        {
            var r = new List<(long, double)>(_count);
            int start = (_head - _count + _ring.Length) % _ring.Length;
            for (int i = 0; i < _count; i++) r.Add(_ring[(start + i) % _ring.Length]);
            return r;
        }
    }
}

/// <summary>
/// 監視量の監視 (設計 01 §7.1)。リセット直後の値を基準に相対誤差を計算し、
/// Notice / Warning の閾値をまたいだときに通知する (同じ水準の通知は繰り返さない)。
/// </summary>
public sealed class InvariantMonitor
{
    private readonly DiagnosticsHub _hub;
    private readonly List<InvariantTrack> _tracks = [];

    public InvariantMonitor(SimulationHost host, DiagnosticsHub hub, int historyLength = 600)
    {
        _hub = hub;
        HistoryLength = historyLength;
        host.Compiled += OnCompiled;
        host.AfterStep += h =>
        {
            int every = Math.Max(1, h.MonitorInterval) * IntervalFactor;
            if (h.Step.Value % every != 0) return;
            long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
            Check(h);
            if (CostBudget > 0) Adapt(System.Diagnostics.Stopwatch.GetElapsedTime(t0).TotalSeconds, every, h.AverageStepSeconds);
        };
    }

    /// <summary>
    /// 監視にかけてよい時間の割合 (物理の 1 ステップの時間に対して、S13-T02)。0 なら調整しない (既定)。
    /// 監視 1 回の時間をステップ数で割った値がこの割合を超えると、監視の間隔を 2 倍にする (最大 MaxIntervalFactor 倍)。
    /// 物理の計算には影響せず、グラフの点と通知の間隔だけが変わる。
    /// </summary>
    public double CostBudget { get; set; }
    public const int MaxIntervalFactor = 64;
    /// <summary>監視の間隔の倍率 (MonitorInterval × これ ステップごとに監視する)。</summary>
    public int IntervalFactor { get; private set; } = 1;

    private void Adapt(double cost, int every, double? stepSeconds)
    {
        if (stepSeconds is not > 0) return;
        double share = cost / every / stepSeconds.Value;
        if (share > CostBudget && IntervalFactor < MaxIntervalFactor) IntervalFactor *= 2;
        else if (share < CostBudget / 4 && IntervalFactor > 1) IntervalFactor /= 2;
    }

    public int HistoryLength { get; }
    public double NoticeThreshold { get; set; } = 1e-6;
    public double WarningThreshold { get; set; } = 1e-3;
    public IReadOnlyList<InvariantTrack> Tracks => _tracks;

    private void OnCompiled(SimulationHost h)
    {
        _tracks.Clear();
        IntervalFactor = 1;
        var settings = h.CurrentScene?.Settings;
        if (settings is not null) { NoticeThreshold = settings.NoticeThreshold; WarningThreshold = settings.WarningThreshold; }
        foreach (var m in h.Modules)
        {
            if (!h.State!.Modules.TryGetValue(m.Id, out var s)) continue;
            foreach (var inv in m.Invariants(s))
            {
                var t = new InvariantTrack(m.Id, inv, HistoryLength);
                t.Baseline = inv.Kind == InvariantKind.Constraint ? 0 : inv.Evaluate(s);
                t.LastValue = t.Baseline;
                _tracks.Add(t);
            }
        }
    }

    /// <summary>相対誤差。Conserved/Balance: |v - v0| / max(|scale|, |v0|)。Constraint: |v| / scale。</summary>
    public static double RelativeError(InvariantKind kind, double value, double baseline, double scale)
    {
        if (double.IsNaN(value) || double.IsInfinity(value)) return double.PositiveInfinity;
        double denom = kind == InvariantKind.Constraint ? Math.Abs(scale) : Math.Max(Math.Abs(scale), Math.Abs(baseline));
        double num = kind == InvariantKind.Constraint ? Math.Abs(value) : Math.Abs(value - baseline);
        if (denom == 0) return num == 0 ? 0 : double.PositiveInfinity;
        return num / denom;
    }

    public void Check(SimulationHost h)
    {
        foreach (var t in _tracks)
        {
            var s = h.State!.Modules[t.Module];
            t.Applicable = t.Invariant.IsApplicable(s);
            if (!t.Applicable) { t.LastError = 0; continue; }   // 対象外の間は点を足さない (グラフが途切れる)
            double v = t.Invariant.Evaluate(s);
            double err = RelativeError(t.Invariant.Kind, v, t.Baseline, t.Invariant.Scale(s));
            t.LastValue = v; t.LastError = err; t.MaxError = Math.Max(t.MaxError, err);
            t.Push(h.Step.Value, err);
            var level = err >= WarningThreshold ? Severity.Warning : err >= NoticeThreshold ? Severity.Notice : Severity.Info;
            if (level > t.Level)
            {
                t.Level = level;
                _hub.Raise(level, $"invariant:{t.Invariant.Key}",
                    string.Format(CultureInfo.InvariantCulture, "{0} の相対誤差が {1:E2} になりました (閾値 {2:E0})",
                        t.Invariant.DisplayName, err, level == Severity.Warning ? WarningThreshold : NoticeThreshold),
                    h.Step);
            }
        }
    }
}
