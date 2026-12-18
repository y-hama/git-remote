using System.Diagnostics;
using Env3D.Compute;
using Env3D.Core.Ids;
using Env3D.Core.Scene;
using Env3D.Simulation.Diagnostics;
using Env3D.Simulation.Modules;

namespace Env3D.Simulation.Control;

/// <summary>シミュレーションの状態 (設計 01 §5.1)。</summary>
public enum SimStatus { Empty, Ready, Running, Paused, Faulted, Exporting, Recomputing }

/// <summary>
/// モジュールを束ねてステップを進める。状態遷移・コマンド適用・時間倍率の調整を担う (設計 01 §4, §5)。
/// 物理の計算はすべてこのクラスのロック内で行い、呼び出し元スレッドに依存しない。
/// </summary>
public sealed class SimulationHost : IDisposable
{
    private readonly object _gate = new();
    private readonly List<IPhysicsModule> _ordered;
    private readonly Dictionary<ModuleId, IModuleStepper> _steppers = [];
    private readonly Queue<ISimCommand> _commands = new();
    private readonly Func<double> _clock;
    private SceneDocument? _initialScene;
    private SimulationState? _state;
    private StepContext? _stepCtx;
    private double _simTimeTarget;
    private Thread? _thread;
    private volatile bool _stopThread;

    public SimulationHost(IEnumerable<IPhysicsModule> modules, ComputeDevice? device = null, Func<double>? clock = null)
    {
        Device = device;
        var all = new List<IPhysicsModule> { new EnvironmentModule() };
        all.AddRange(modules);
        _ordered = TopologicalOrder(all);
        var sw = Stopwatch.StartNew();
        _clock = clock ?? (() => sw.Elapsed.TotalSeconds);
    }

    public ComputeDevice? Device { get; }
    public SimStatus Status { get; private set; } = SimStatus.Empty;
    public string? FaultMessage { get; private set; }
    public IReadOnlyList<IPhysicsModule> Modules => _ordered;
    public ForceAccumulator Accumulated { get; } = new();
    public IntegrationOwnership Ownership { get; } = new();
    public TimeScaleController TimeScale { get; } = new();
    /// <summary>直前のフレームで物理にかかった実時間 (秒)。描画の解像度の自動調整に使う。</summary>
    public double LastFrameCost { get; private set; }
    public ICommandRecorder? Recorder { get; set; }
    /// <summary>1 フレームの処理時間の内訳 (S13-T01)。物理・監視 (AfterStep)・公開 (Published) を分けて測る。</summary>
    public FrameProfiler Profiler { get; } = new();

    /// <summary>このステップ数ごとに監視を行う (S01-T06 で使う)。</summary>
    public int MonitorInterval { get; set; } = 10;

    public SimulationState? State => _state;

    private double _stepSeconds;
    private long _stepsTimed;
    /// <summary>1 ステップの計算にかかった実時間の平均 (秒、物理のみ)。まだ測っていなければ null。精密再計算の所要時間の見込みに使う。</summary>
    public double? AverageStepSeconds { get { lock (_gate) return _stepsTimed > 0 ? _stepSeconds / _stepsTimed : null; } }
    /// <summary>最後に読込/確定したシーン (変更しないこと)。</summary>
    public SceneDocument? CurrentScene => _initialScene;
    public StepIndex Step => _state?.Step ?? StepIndex.Zero;
    public double Time => _state?.Time ?? 0;

    public event Action<SimStatus>? StatusChanged;
    /// <summary>コンパイル直後 (Load/Reset/CommitEdit) に呼ばれる (ロック内)。監視の基準値取得に使う。</summary>
    public event Action<SimulationHost>? Compiled;
    /// <summary>ステップ後に呼ばれる (ロック内)。監視・公開の差し込み口。</summary>
    public event Action<SimulationHost>? AfterStep;
    /// <summary>フレームの区切りで呼ばれる (ロック内)。描画用の公開に使う。</summary>
    public event Action<SimulationHost>? Published;

    /// <summary>
    /// 依存 (DependsOn) によるトポロジカル順。同順位は ModuleId の辞書順 (決定的)。循環は例外。
    /// </summary>
    public static List<IPhysicsModule> TopologicalOrder(IEnumerable<IPhysicsModule> modules)
    {
        var byId = new Dictionary<ModuleId, IPhysicsModule>();
        foreach (var m in modules)
            if (!byId.TryAdd(m.Id, m)) throw new InvalidOperationException($"モジュール ID {m.Id} が重複しています");
        var indeg = byId.Keys.ToDictionary(k => k, _ => 0);
        var outs = byId.Keys.ToDictionary(k => k, _ => new List<ModuleId>());
        foreach (var m in byId.Values)
            foreach (var d in m.DependsOn)
            {
                if (!byId.ContainsKey(d)) throw new InvalidOperationException($"{m.Id} の依存先 {d} がありません");
                indeg[m.Id]++;
                outs[d].Add(m.Id);
            }
        var ready = new SortedSet<ModuleId>(indeg.Where(p => p.Value == 0).Select(p => p.Key));
        var result = new List<IPhysicsModule>();
        while (ready.Count > 0)
        {
            var id = ready.Min;
            ready.Remove(id);
            result.Add(byId[id]);
            foreach (var o in outs[id])
                if (--indeg[o] == 0) ready.Add(o);
        }
        if (result.Count != byId.Count) throw new InvalidOperationException("モジュールの依存が循環しています");
        return result;
    }

    // ---- 状態遷移 ----

    /// <summary>シーンを読み込み (コンパイルし) Ready にする。実行中なら先に止める。</summary>
    public void Load(SceneDocument scene)
    {
        StopThread();
        lock (_gate)
        {
            _initialScene = scene.Clone();
            CompileLocked();
        }
    }

    /// <summary>初期状態に戻す (最後に読込/確定したシーンを再コンパイル)。</summary>
    public void Reset()
    {
        StopThread();
        lock (_gate)
        {
            if (_initialScene is null) throw new InvalidOperationException("シーンが読み込まれていません");
            if (Status is SimStatus.Exporting or SimStatus.Recomputing)
                throw new InvalidOperationException($"{Status} 中はリセットできません");
            CompileLocked();
        }
    }

    /// <summary>編集の確定。Ready / Paused 中のみ。時刻 0 から Ready に戻る。</summary>
    public void CommitEdit(SceneDocument scene)
    {
        lock (_gate)
        {
            if (Status is not (SimStatus.Ready or SimStatus.Paused))
                throw new InvalidOperationException($"{Status} 中は編集を確定できません");
            _initialScene = scene.Clone();
            CompileLocked();
        }
    }

    /// <summary>
    /// スナップショットからの復元 (S01-T08)。シーンをコンパイルしてから restore で状態を上書きし、Paused にする。
    /// restore の後に積分の担当表を状態から作り直す。
    /// </summary>
    public void Restore(SceneDocument scene, Action<SimulationState, SimulationHost> restore)
    {
        StopThread();
        lock (_gate)
        {
            _initialScene = scene.Clone();
            CompileLocked();
            restore(_state!, this);
            Ownership.Clear();
            foreach (var (id, s) in _state!.Modules)
                if (s is IIntegratingState integ)
                    foreach (var e in integ.IntegratedEntities) Ownership.Assign(e, id);
            _state.Index.Rebuild(_state.Modules.Values);
            _simTimeTarget = _state.Time;
            SetStatus(SimStatus.Paused);
            Restored?.Invoke(this);
            Published?.Invoke(this);
        }
    }

    /// <summary>Restore の直後に呼ばれる (ロック内)。</summary>
    public event Action<SimulationHost>? Restored;

    /// <summary>ロック内で処理を行う (保存などで状態の一貫した読み取りが要るとき)。</summary>
    public T WithLock<T>(Func<SimulationHost, T> f)
    {
        lock (_gate) return f(this);
    }

    /// <summary>再生 (バックグラウンドスレッドで実時間に合わせて進める)。</summary>
    public void Play() => Play(startThread: true);

    /// <summary>startThread=false ならスレッドを起こさず状態だけ Running にする (RunFrame を自分で呼ぶ用途・テスト用)。</summary>
    public void Play(bool startThread)
    {
        lock (_gate)
        {
            if (Status is not (SimStatus.Ready or SimStatus.Paused))
                throw new InvalidOperationException($"{Status} から再生はできません");
            _simTimeTarget = _state!.Time;
            SetStatus(SimStatus.Running);
        }
        if (startThread) StartThread();
    }

    /// <summary>一時停止。進行中のステップの完了後に止まる。</summary>
    public void Pause()
    {
        StopThread();
        lock (_gate)
        {
            if (Status == SimStatus.Running) SetStatus(SimStatus.Paused);
            LastFrameCost = 0;
        }
    }

    /// <summary>Ready / Paused から n ステップ進めて Paused にする。</summary>
    public void StepFrames(int n = 1)
    {
        lock (_gate)
        {
            if (Status is not (SimStatus.Ready or SimStatus.Paused))
                throw new InvalidOperationException($"{Status} からステップ実行はできません");
            long f0 = Stopwatch.GetTimestamp();
            for (int i = 0; i < n && Status != SimStatus.Faulted; i++) StepOnceLocked();
            if (Status != SimStatus.Faulted) SetStatus(SimStatus.Paused);
            PublishLocked();
            Profiler.EndFrame(Stopwatch.GetTimestamp() - f0);
        }
    }

    /// <summary>書き出し・精密再計算などの長い処理に入る (Paused からのみ)。</summary>
    public void EnterExclusive(SimStatus mode)
    {
        if (mode is not (SimStatus.Exporting or SimStatus.Recomputing)) throw new ArgumentOutOfRangeException(nameof(mode));
        lock (_gate)
        {
            if (Status != SimStatus.Paused) throw new InvalidOperationException($"{mode} には Paused からのみ入れます");
            SetStatus(mode);
        }
    }

    /// <summary>書き出し中 (Exporting) のまま n ステップ進める。高画質の連番用 (設計 04 §8)。進め方は通常の実行と同じ。</summary>
    public void StepWhileExclusive(int n = 1)
    {
        lock (_gate)
        {
            if (Status != SimStatus.Exporting) throw new InvalidOperationException($"{Status} では書き出し中のステップ実行はできません");
            for (int i = 0; i < n && Status != SimStatus.Faulted; i++) StepOnceLocked();
            if (Status == SimStatus.Faulted) throw new InvalidOperationException("シミュレーションが停止しました");
            PublishLocked();
        }
    }

    public void ExitExclusive()
    {
        lock (_gate)
        {
            if (Status is SimStatus.Exporting or SimStatus.Recomputing) SetStatus(SimStatus.Paused);
        }
    }

    /// <summary>操作コマンドを予約する。次のステップの先頭で適用される。</summary>
    public void Enqueue(ISimCommand command)
    {
        lock (_gate) _commands.Enqueue(command);
    }

    // ---- 実時間の進行 ----

    /// <summary>
    /// 1 フレーム分 (実時間 wallDt 秒) 進める。Running 以外では何もしない。
    /// 目標のシミュレーション時刻 = 前回の目標 + wallDt × 実効時間倍率。物理にかかった時間で倍率を調整する。
    /// </summary>
    public int RunFrame(double wallDt)
    {
        lock (_gate)
        {
            if (Status != SimStatus.Running) return 0;
            long f0 = Stopwatch.GetTimestamp();
            double start = _clock();
            _simTimeTarget += wallDt * TimeScale.Effective;
            int steps = 0;
            // 遅れが大きくなりすぎたら追いつくのをあきらめる (1 フレームで最大 4 フレーム分の時間)
            double deadline = start + 4 * wallDt;
            while (_state!.Time < _simTimeTarget - 1e-12 && Status == SimStatus.Running)
            {
                StepOnceLocked();
                steps++;
                if (_clock() > deadline) { _simTimeTarget = _state.Time; break; }
                // 一時停止の要求があれば、追いつくための残りのステップを待たずに抜ける (どこで止まるかは元々実時間で決まる)
                if (_stopThread) { _simTimeTarget = _state.Time; break; }
            }
            LastFrameCost = _clock() - start;
            TimeScale.Report(LastFrameCost, wallDt);
            PublishLocked();
            Profiler.EndFrame(Stopwatch.GetTimestamp() - f0);
            return steps;
        }
    }

    private void StartThread()
    {
        _stopThread = false;
        _thread = new Thread(ThreadLoop) { IsBackground = true, Name = "Env3D.Physics" };
        _thread.Start();
    }

    private void StopThread()
    {
        var t = _thread;
        if (t is null) return;
        _stopThread = true;
        if (Thread.CurrentThread == t) { _thread = null; return; }   // 自分のスレッドからは待たない (合図を残してループを抜けさせる)
        t.Join();
        _thread = null;
        _stopThread = false;   // RunFrame の途中で抜ける合図は止め終わったら下ろす (スレッドなしの RunFrame に残さない)
    }

    private void ThreadLoop()
    {
        double frame = 1.0 / Math.Max(1, _initialScene?.Settings.TargetFps ?? 60);
        double last = _clock();
        while (!_stopThread)
        {
            double now = _clock();
            double wall = Math.Min(now - last, 0.25);
            last = now;
            if (wall > 0) RunFrame(wall);
            if (Status != SimStatus.Running) break;
            double sleep = frame - (_clock() - now);
            if (sleep > 0) Thread.Sleep(TimeSpan.FromSeconds(sleep));
        }
    }

    // ---- 1 ステップ (設計 01 §4 の流れ) ----

    private void StepOnceLocked()
    {
        var state = _state!;
        try
        {
            // 1. 操作コマンドの適用
            var cctx = new CommandContext { Accumulated = Accumulated, Ownership = Ownership };
            while (_commands.Count > 0)
            {
                var c = _commands.Dequeue();
                c.Apply(state, cctx);
                if (c.AffectsPhysics) Recorder?.Record(state.Step, state.Time, c);
            }

            // 刻み: 基本刻みと各モジュールの安定条件の最小
            double dt = _initialScene!.Settings.BaseDt;
            foreach (var m in _ordered)
                if (state.Modules.TryGetValue(m.Id, out var s)) dt = Math.Min(dt, _steppers[m.Id].MaxStableDt(s));
            if (!(dt > 0) || double.IsInfinity(dt)) throw new SimulationFaultException($"時間刻みが不正です ({dt})");

            // 2. 各モジュールを実行順に
            long t0 = Stopwatch.GetTimestamp();
            var ctx = _stepCtx!;
            ctx.Dt = dt; ctx.Step = state.Step; ctx.Time = state.Time;
            // 連成の量をステップの初めの値で写す (S13-T08。結果がモジュールの順に依らない)
            foreach (var m in _ordered)
                if (state.Modules.TryGetValue(m.Id, out var s)) _steppers[m.Id].PrepareCoupling(s, ctx);
            foreach (var m in _ordered)
                if (state.Modules.TryGetValue(m.Id, out var s))
                {
                    long m0 = Stopwatch.GetTimestamp();
                    _steppers[m.Id].Step(s, ctx);
                    Profiler.AddModule(m.Id.Value, Stopwatch.GetTimestamp() - m0);
                }

            // 3. 受け渡し型の力の面を切り替え
            Accumulated.Swap();
            _stepSeconds += Stopwatch.GetElapsedTime(t0).TotalSeconds; _stepsTimed++;

            state.Step = state.Step.Next;
            state.Time += dt;

            // 4. 積分の担当の検査
            var errors = Ownership.Verify(state.Modules.Values.OfType<IIntegratingState>()
                .Select(s => (((IModuleState)s).Module, s.IntegratedEntities)));
            if (errors.Count > 0) throw new SimulationFaultException(string.Join("\n", errors));

            // 5. 監視 (S01-T06)、6. 公開はフレーム単位
            Profiler.AddStep();
            long a0 = Stopwatch.GetTimestamp();
            AfterStep?.Invoke(this);
            Profiler.AddMonitor(Stopwatch.GetTimestamp() - a0);
        }
        catch (Exception ex)
        {
            Fault(ex is SimulationFaultException ? ex.Message : $"{ex.GetType().Name}: {ex.Message}");
        }
    }

    /// <summary>発散などでエラー停止にする (一時停止扱い。Reset で Ready に戻る)。</summary>
    public void Fault(string message)
    {
        FaultMessage = message;
        SetStatus(SimStatus.Faulted);
    }

    private void CompileLocked()
    {
        _state?.Dispose();
        _commands.Clear();
        Accumulated.Clear();
        Ownership.Clear();
        FaultMessage = null;
        var scene = _initialScene!;
        var mctx = new ModuleContext(scene, Device);
        var state = new SimulationState { Step = StepIndex.Zero, Time = 0 };
        _steppers.Clear();
        foreach (var m in _ordered)
        {
            var s = m.Compile(scene, mctx);
            state.Modules[m.Id] = s;
            _steppers[m.Id] = m.CreateStepper(mctx);
            if (s is IIntegratingState integ)
                foreach (var e in integ.IntegratedEntities) Ownership.Assign(e, m.Id);
        }
        state.Index.Rebuild(state.Modules.Values);
        if (state.Modules.TryGetValue(EnvironmentModule.ModuleIdValue, out var envState)) EnvironmentModule.Attach(envState, state);
        _state = state;
        _stepCtx = new StepContext { State = state, Accumulated = Accumulated, Ownership = Ownership, Device = Device };
        TimeScale.ResetEffective();
        Profiler.Reset();
        _simTimeTarget = 0;
        SetStatus(SimStatus.Ready);
        Compiled?.Invoke(this);
        Published?.Invoke(this);
    }

    /// <summary>描画などへの公開 (ロック内)。かかった時間を Profiler に数える。</summary>
    private void PublishLocked()
    {
        long p0 = Stopwatch.GetTimestamp();
        Published?.Invoke(this);
        Profiler.AddPublish(Stopwatch.GetTimestamp() - p0);
    }

    private void SetStatus(SimStatus s)
    {
        if (Status == s) return;
        Status = s;
        StatusChanged?.Invoke(s);
    }

    public void Dispose()
    {
        StopThread();
        lock (_gate) { _state?.Dispose(); _state = null; }
    }
}

public sealed class SimulationFaultException(string message) : Exception(message);
