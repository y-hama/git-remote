using System.Diagnostics;

namespace Env3D.Simulation.Diagnostics;

/// <summary>モジュール 1 つの、1 フレームあたりのステップ時間 (ms)。</summary>
public sealed record ModuleTiming(string Module, double Ms);

/// <summary>
/// 1 フレームの処理時間の内訳 (S13-T01)。値は直近のフレームの指数移動平均 (ms)。FrameMaxMs は直近の約 2 秒間で最も重かったフレーム
/// (監視などが数ステップに 1 回だけ重いと平均には出にくいので、引っかかりを見つけるために持つ)。
/// </summary>
public sealed record FrameTimings(
    double FrameMs, double FrameMaxMs, double PhysicsMs, double MonitorMs, double PublishMs, double OtherMs,
    double StepsPerFrame, IReadOnlyList<ModuleTiming> Modules)
{
    public static readonly FrameTimings Empty = new(0, 0, 0, 0, 0, 0, 0, []);
}

/// <summary>
/// シミュレーションの 1 フレーム (RunFrame / StepFrames) の区間ごとの時間を集計する。
/// 書き込みはシミュレーションのロックの中 (1 スレッド)、読み出しは任意のスレッドから。物理の結果には影響しない。
/// </summary>
public sealed class FrameProfiler
{
    private const double Alpha = 0.2;          // 指数移動平均の重み
    private const double MaxWindowSeconds = 2;
    private readonly object _gate = new();
    private readonly Dictionary<string, double> _moduleAcc = [];
    private readonly Dictionary<string, double> _moduleAvg = [];
    private readonly Queue<(long At, double Ms)> _recent = new();
    private double _physicsAcc, _monitorAcc, _publishAcc;
    private int _stepsAcc;
    private bool _any;
    private double _frame, _physics, _monitor, _publish, _other, _steps;
    private FrameTimings _snapshot = FrameTimings.Empty;

    /// <summary>直近の集計 (変更しない)。</summary>
    public FrameTimings Current { get { lock (_gate) return _snapshot; } }

    /// <summary>集計した区間の通算 (ms)。計測ツール (bench) で合計を出すのに使う。</summary>
    public (double Physics, double Monitor, double Publish, double Frame, long Frames, long Steps) Totals { get { lock (_gate) return _totals; } }
    private (double Physics, double Monitor, double Publish, double Frame, long Frames, long Steps) _totals;

    internal void AddModule(string module, long ticks)
    {
        double ms = ticks * 1000.0 / Stopwatch.Frequency;
        _moduleAcc[module] = _moduleAcc.GetValueOrDefault(module) + ms;
        _physicsAcc += ms;
    }

    internal void AddMonitor(long ticks) => _monitorAcc += ticks * 1000.0 / Stopwatch.Frequency;
    internal void AddPublish(long ticks) => _publishAcc += ticks * 1000.0 / Stopwatch.Frequency;
    internal void AddStep() => _stepsAcc++;

    /// <summary>フレームの終わり。frameTicks はフレーム全体の時間。</summary>
    internal void EndFrame(long frameTicks)
    {
        double frame = frameTicks * 1000.0 / Stopwatch.Frequency;
        double other = Math.Max(0, frame - _physicsAcc - _monitorAcc - _publishAcc);
        lock (_gate)
        {
            double a = _any ? Alpha : 1;
            _frame += a * (frame - _frame);
            _physics += a * (_physicsAcc - _physics);
            _monitor += a * (_monitorAcc - _monitor);
            _publish += a * (_publishAcc - _publish);
            _other += a * (other - _other);
            _steps += a * (_stepsAcc - _steps);
            foreach (var k in _moduleAvg.Keys.Union(_moduleAcc.Keys).ToList())
            {
                double v = _moduleAcc.GetValueOrDefault(k);
                _moduleAvg[k] = _moduleAvg.TryGetValue(k, out var old) && _any ? old + Alpha * (v - old) : v;
            }
            _any = true;
            long now = Stopwatch.GetTimestamp();
            _recent.Enqueue((now, frame));
            while (_recent.Count > 0 && (now - _recent.Peek().At) > MaxWindowSeconds * Stopwatch.Frequency) _recent.Dequeue();
            double max = 0;
            foreach (var (_, ms) in _recent) max = Math.Max(max, ms);
            _totals = (_totals.Physics + _physicsAcc, _totals.Monitor + _monitorAcc, _totals.Publish + _publishAcc, _totals.Frame + frame,
                _totals.Frames + 1, _totals.Steps + _stepsAcc);
            _snapshot = new FrameTimings(_frame, max, _physics, _monitor, _publish, _other, _steps,
                [.. _moduleAvg.OrderByDescending(p => p.Value).ThenBy(p => p.Key, StringComparer.Ordinal).Select(p => new ModuleTiming(p.Key, p.Value))]);
        }
        _moduleAcc.Clear();
        _physicsAcc = _monitorAcc = _publishAcc = 0;
        _stepsAcc = 0;
    }

    /// <summary>集計を捨てる (シーンの読み込み・リセットのとき)。</summary>
    public void Reset()
    {
        lock (_gate)
        {
            _moduleAvg.Clear(); _recent.Clear();
            _frame = _physics = _monitor = _publish = _other = _steps = 0;
            _any = false;
            _totals = default;
            _snapshot = FrameTimings.Empty;
        }
        _moduleAcc.Clear();
        _physicsAcc = _monitorAcc = _publishAcc = 0;
        _stepsAcc = 0;
    }
}
