using System.Globalization;
using System.Text;
using Env3D.Core.Ids;
using Env3D.Core.Mathematics;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;
using Env3D.Simulation.Modules;

namespace Env3D.Simulation.Persistence;

/// <summary>
/// 実行中の値を CSV に書き出す (設計 06 §6.1、FR-11)。EverySteps ステップごとに 1 行 (時刻・ステップ・物体ごとの位置・速度・角速度・
/// 監視量の相対誤差)。UTF-8 (BOM 付き)、1 行目は列名 (日本語名 + 単位)、数値は往復できる桁 (時刻は 17 桁) で書く。逐次追記する。
/// 列は最初の行を書くときに決める (エンティティの番号順、監視量はその時点の一覧の順)。
/// </summary>
public sealed class CsvRecorder : IDisposable
{
    private readonly SimulationHost _host;
    private readonly InvariantMonitor? _monitor;
    private readonly StreamWriter _w;
    private List<EntityId>? _entities;
    private List<InvariantTrack>? _tracks;
    private readonly Action<SimulationHost> _onStep;
    private readonly object _gate = new();
    private bool _closed;

    public CsvRecorder(SimulationHost host, InvariantMonitor? monitor, string path, int everySteps = 1)
    {
        if (everySteps < 1) throw new ArgumentException("記録の間隔は 1 ステップ以上にしてください");
        _host = host; _monitor = monitor; EverySteps = everySteps; Path = path;
        Directory.CreateDirectory(System.IO.Path.GetDirectoryName(System.IO.Path.GetFullPath(path))!);
        _w = new StreamWriter(path, false, new UTF8Encoding(encoderShouldEmitUTF8Identifier: true));
        _onStep = h => { if (h.Step.Value % EverySteps == 0) WriteRow(); };
        host.AfterStep += _onStep;
        WriteRow();   // 開始時点の値
    }

    public string Path { get; }
    public int EverySteps { get; }
    public long Rows { get; private set; }

    private static string F(double v) => v.ToString("R", CultureInfo.InvariantCulture);

    private static string Quote(string s) => s.Contains(',') || s.Contains('"') ? "\"" + s.Replace("\"", "\"\"") + "\"" : s;

    private Dictionary<EntityId, (Vec3d X, Vec3d V, Vec3d W)> Read()
    {
        var d = new Dictionary<EntityId, (Vec3d, Vec3d, Vec3d)>();
        foreach (var s in _host.State!.Modules.Values)
            if (s is IKinematicsState k) k.ReadKinematics((id, x, v, w) => d[id] = (x, v, w));
        return d;
    }

    private void WriteRow()
    {
        lock (_gate) { if (!_closed) WriteRowLocked(); }
    }

    private void WriteRowLocked()
    {
        if (_host.State is null) return;
        var data = Read();
        if (_entities is null)
        {
            _entities = [.. data.Keys.OrderBy(e => e.Value)];
            _tracks = _monitor is null ? [] : [.. _monitor.Tracks];
            var names = _host.CurrentScene?.Entities.ToDictionary(e => e.Id, e => e.Name) ?? [];
            var cols = new List<string> { "時刻 [s]", "ステップ" };
            foreach (var id in _entities)
            {
                string n = names.TryGetValue(id, out var nm) && !string.IsNullOrEmpty(nm) ? nm : $"#{id.Value}";
                foreach (var (q, u) in new[] { ("位置", "m"), ("速度", "m/s"), ("角速度", "rad/s") })
                    foreach (var ax in new[] { "x", "y", "z" }) cols.Add($"{n} {q} {ax} [{u}]");
            }
            foreach (var t in _tracks!) cols.Add($"{t.Invariant.DisplayName} (相対誤差)");
            _w.WriteLine(string.Join(",", cols.Select(Quote)));
        }
        var row = new StringBuilder();
        row.Append(_host.Time.ToString("G17", CultureInfo.InvariantCulture)).Append(',').Append(_host.Step.Value);
        foreach (var id in _entities)
        {
            if (data.TryGetValue(id, out var k))
                foreach (var v in new[] { k.X, k.V, k.W }) row.Append(',').Append(F(v.X)).Append(',').Append(F(v.Y)).Append(',').Append(F(v.Z));
            else row.Append(',', 9);
        }
        foreach (var t in _tracks!)
        {
            var s = _host.State.Modules[t.Module];
            if (!t.Invariant.IsApplicable(s)) { row.Append(','); continue; }
            double err = InvariantMonitor.RelativeError(t.Invariant.Kind, t.Invariant.Evaluate(s), t.Baseline, t.Invariant.Scale(s));
            row.Append(',').Append(F(err));
        }
        _w.WriteLine(row.ToString());
        _w.Flush();
        Rows++;
    }

    public void Dispose()
    {
        _host.AfterStep -= _onStep;
        lock (_gate)
        {
            if (_closed) return;
            _closed = true;
            _w.Dispose();
        }
    }
}
