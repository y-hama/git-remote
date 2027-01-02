using System.Collections.Immutable;
using System.Collections.Concurrent;
using System.Diagnostics;
using System.Text.Json;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Learning;
using UniPhys.Physics;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;
using UniPhys.Recording;
using UniPhys.Rendering;

namespace UniPhys.Backend;

/// <summary>ある瞬間の全状態の写し。不変なので、描画や配信がそのまま読める。</summary>
public sealed record EngineState(Scene Scene, long Revision, RunState Run, long Step, double Time, double TimeStep, double TimeScale)
{
    /// <summary>物理で動いた物体を今の位置に置いたシーン。画面に出すのはこちらで、Scene は時刻0の設定のままである。</summary>
    public Scene Shown { get; init; } = Scene;
    /// <summary>動いた物体の状態。まだ動かしていなければ null。</summary>
    public WorldView? World { get; init; }
    /// <summary>確かめの今の値。順はシーンの確かめと同じ。</summary>
    public ImmutableArray<CheckPoint> Checks { get; init; } = [];
    /// <summary>元の形のままでない物体の、今の表面。</summary>
    public IReadOnlyDictionary<Guid, Surface>? Surfaces => ShownSurfaces ?? World?.Surfaces;
    /// <summary>別の時刻の姿を加えた時の表面。</summary>
    public IReadOnlyDictionary<Guid, Surface>? ShownSurfaces { get; init; }
    /// <summary>過去の時刻を見ている時の、その時刻 [s]。null なら今。World と Shown は、その時刻のもの。</summary>
    public double? ViewTime { get; init; }
    /// <summary>記録した動きを見返している。</summary>
    public bool Replaying { get; init; }
    /// <summary>戻って見られる時刻の範囲 [s]。</summary>
    public (double Start, double End) History { get; init; }
    /// <summary>計算を続けられずに止まった理由。</summary>
    public LocalizedText? Halt { get; init; }
    public Guid? Selection { get; init; }
    /// <summary>Selection と一緒に選んでいる物。ハンドルで一緒に動かす。</summary>
    public ImmutableArray<Guid> AlsoSelected { get; init; } = [];
    /// <summary>編集画面で開いている Structure。画面には、これと照明とカメラだけを描く。</summary>
    public Guid? EditingStructure { get; init; }
    public GizmoMode GizmoMode { get; init; }
    /// <summary>ハンドルで動かす時の刻み [m]。0 なら刻まない。</summary>
    public double Snap { get; init; }
    public int Width { get; init; } = 1280;
    public int Height { get; init; } = 720;
    public bool Dirty { get; init; }
    public string? Path { get; init; }
    public Controls Controls { get; init; }
    /// <summary>出している重心の軌跡の、目盛りの間隔 [s]、覚えた状態の間隔 [s]、補う誤差 [m]。出していなければ null。</summary>
    public (double Tick, double Spacing, double Error)? Trail { get; init; }
    public double StepsPerSecond { get; init; }
    public bool CanUndo { get; init; }
    public bool CanRedo { get; init; }
    /// <summary>出力する画像の縦横比。画面には、その範囲がすべて入るように描く。null なら普段の範囲。</summary>
    public double? PreviewAspect { get; init; }
    /// <summary>学習設定の画面を開いていて、編集の対象がユニットか。</summary>
    public bool EditingUnit { get; init; }
    public OutputState? Output { get; init; }
}

public sealed record RenderedFrame(long Number, int Width, int Height, long Revision, double Time, byte[] Jpeg, IReadOnlyList<CameraShot> Cameras, bool Estimated = false);

/// <summary>物に付けたカメラの映像。圧縮は、送る時に1度だけ行う。</summary>
public sealed class CameraShot(Guid camera, string name, Rendering.Image image)
{
    private readonly Lazy<byte[]> jpeg = new(() => ImageEncoder.Jpeg(image));

    public Guid Camera => camera;
    public string Name => name;
    public Rendering.Image Image => image;
    public byte[] Jpeg => jpeg.Value;
}

/// <summary>描画についての数値の写し。時間は1枚あたり [s]。</summary>
/// <summary>画面の絵が普段どおりに出ていない理由。</summary>
public sealed record RenderNotice(string Ja, string En, bool Failed);

public sealed record RenderStats(int Fps, double ActualFps, double Occupancy, double Limit, bool Overloaded, double Compute, double Transfer, double Encode);

/// <summary>
/// シミュレーション、描画、圧縮のスレッドを持つ。状態を変えられるのはシミュレーションスレッドだけで、
/// 変更は Invoke で順番に行い、描画は State の写しだけを読む。
/// </summary>
public sealed class Engine : IDisposable
{
    private volatile string learningSource = "";
    /// <summary>次の学習が引き継ぐ学習結果のファイル。空なら初めから学ぶ。</summary>
    public string LearningSource { get => learningSource; set => learningSource = value; }

    private const int KeptFrames = 16;

    /// <summary>選択とハンドル操作のために覚えておく、描いた時の条件。</summary>
    private sealed record Drawn(long Number, Scene Scene, Camera Camera, int Width, int Height, IReadOnlyDictionary<Guid, Surface>? Surfaces, bool Joints);

    private sealed record Drawing(long Number, Rendering.Image Image, EngineState State, (TimeSpan Compute, TimeSpan Transfer)? Times, IReadOnlyList<CameraShot> Cameras, bool Refined = false, bool Estimated = false);

    private readonly ComputeDevices devices;
    private readonly BlockingCollection<Action> commands = [];
    private readonly CancellationTokenSource stop = new();
    private readonly Thread simulation, rendering, encoding;
    private readonly SimulationSession session;
    private readonly RenderLoad load = new();
    private readonly Queue<double> shown = new();
    private readonly Stopwatch clock = Stopwatch.StartNew();
    private readonly AutoResetEvent changed = new(false);
    private readonly Queue<Drawn> history = new();
    private readonly ConcurrentQueue<(Drawn Frame, int X, int Y, TaskCompletionSource<Guid?> Result)> picks = new();
    private readonly BlockingCollection<Drawing> drawings = [];
    private readonly ConcurrentBag<byte[]> recycled = [];
    // 圧縮中の1枚と、次の1枚まで。これ以上先に描くと、操作への反応が遅れる。
    private readonly SemaphoreSlim slots = new(2);
    /// <summary>静止画と録画のために、描画スレッドで行う処理。続きがあれば true を返す。</summary>
    private readonly ConcurrentQueue<Func<RayTracer, bool>> outputs = new();
    /// <summary>時刻0からの状態の履歴。CSV に出すため。</summary>
    private readonly List<SeriesRow> series = [];
    private Recorder? recorder;
    /// <summary>過去の時刻を見るための、状態の履歴。シミュレーションスレッドだけが使う。</summary>
    private readonly History record = new();
    /// <summary>Shown を作った時の条件。同じなら作り直さない。</summary>
    private (Scene? Scene, WorldView? World, double? ViewTime, Guid? Trail, bool Paused) composed;
    private long outputId;
    /// <summary>学習設定の画面を開いている間、普段のシーンを預かる。</summary>
    private Scene? stashed;
    private volatile LearningRun? learning;
    private volatile PolicyRun? autonomy;

    private volatile EngineState state;
    private volatile RenderedFrame? frame;
    private volatile RenderStats stats;
    private volatile string renderDevice;
    private readonly ILogger<Engine>? logger;
    /// <summary>描画の準備を始めた時刻と、1枚を描き始めた時刻 [s]。していなければ -1。</summary>
    private double preparingSince = -1, drawingSince = -1;
    private volatile string? renderFailure;
    private TaskCompletionSource nextFrame = new(TaskCreationOptions.RunContinuationsAsynchronously);
    private Scene saved;
    private GizmoDrag? drag;
    private Scene? dragFrom;
    /// <summary>今のドラッグを、元に戻せるように記録したか。1回のドラッグは、まとめて1回で戻す。</summary>
    private bool dragRecorded;
    /// <summary>学習設定の画面を開いている間の、普段のシーンの「元に戻す」の記録。</summary>
    private SimulationSession.EditHistory mainHistory = SimulationSession.EditHistory.Empty;
    /// <summary>掴んだ物に、フィックスした関節でつながった物を付いてこさせる計算。無ければ null。</summary>
    private JointPoser? poser;
    private readonly Lazy<ComputeDevices> meterDevices = new(() => new(cpuOnly: true));
    private LightMeter? meter;

    public Engine(ComputeDevices devices, MeshStore meshes, ILogger<Engine>? logger = null)
    {
        this.logger = logger;
        this.devices = devices;
        Meshes = meshes;
        session = new(Scene.CreateForViewing(), scene => Worlds.Create(scene, devices.AcceleratorFor(DeviceRole.Physics), meshes));
        // 光の確かめは、画面の描画と別の道具で測る（描画のスレッドと同じデバイスを同時に使わない）。
        session.Light = (scene, camera, quantity) =>
        {
            meter ??= new(meterDevices.Value.AcceleratorFor(DeviceRole.Rendering), meshes.Find);
            return meter.Measure(scene, camera, quantity);
        };
        saved = session.Scene;
        renderDevice = devices.DeviceFor(DeviceRole.Rendering).Id;
        state = new(session.Scene, session.Revision, session.State, 0, 0, session.TimeStep, 1);
        stats = ReadStats();
        simulation = new(() => Guard(Simulate)) { IsBackground = true, Name = "Simulation" };
        rendering = new(() => Guard(Render)) { IsBackground = true, Name = "Rendering" };
        encoding = new(() => Guard(Encode)) { IsBackground = true, Name = "Encoding" };
        simulation.Start();
        rendering.Start();
        encoding.Start();
    }

    public MeshStore Meshes { get; }
    public EngineState State => state;
    public RenderStats Stats => stats;
    public RenderedFrame? LatestFrame => frame;
    /// <summary>絵が出ていない、または遅れている時の説明。普段どおりなら null。</summary>
    public RenderNotice? RenderNotice
    {
        get
        {
            if (renderFailure is { } failure)
                return new($"描画に失敗しました: {failure}", $"Rendering failed: {failure}", true);
            var now = clock.Elapsed.TotalSeconds;
            if (Volatile.Read(ref preparingSince) is >= 0 and var from && now - from >= 1)
                return new($"描画を準備しています（{now - from:F0} 秒）。初めの起動と、更新した後の起動は、数分かかることがあります。終わるまではグリッドと軸だけを表示します。",
                    $"Preparing the renderer ({now - from:F0} s). The first start, and the first start after an update, can take a few minutes. Only the grid and axes are shown until then.", false);
            // GPU のカーネルの変換中は、描画も計算も待たされるので、その名前を示す。
            if (KernelLoads.Current is { Seconds: >= 3 } loading)
                return new($"GPU 用の計算を変換しています: {loading.Name}（{loading.Seconds:F0} 秒）。この間は GPU は働きません。初回と更新後だけです。",
                    $"Compiling a GPU kernel: {loading.Name} ({loading.Seconds:F0} s). The GPU is idle meanwhile. This happens on the first run and after updates.", false);
            if (Volatile.Read(ref drawingSince) is >= 0 and var began && now - began >= 3)
                return new($"描画に時間がかかっています（{now - began:F0} 秒）", $"Rendering is taking long ({now - began:F0} s)", false);
            return null;
        }
    }
    /// <summary>裏で回している学習。無ければ null。</summary>
    public LearningRun? Learning => learning;
    private PlanRun? plan;
    /// <summary>実行中の学習の計画。</summary>
    public PlanRun? Plan => Volatile.Read(ref plan);
    /// <summary>実行中の学習の計画を替える。前の計画は、呼んだ側が片付ける。</summary>
    public PlanRun? SwapPlan(PlanRun? next) => Interlocked.Exchange(ref plan, next);
    /// <summary>学習結果で普段のシーンを動かしている。無ければ null。</summary>
    public PolicyRun? Autonomy => autonomy;
    public ComputeDevices Devices => devices;
    /// <summary>画面に出すものが変わった。</summary>
    public void Redraw() => changed.Set();

    /// <summary>スレッドが例外で止まった時に完了する。ホストはこれを受けて終了する。</summary>
    public TaskCompletionSource<Exception> Failed { get; } = new(TaskCreationOptions.RunContinuationsAsynchronously);

    /// <summary>シミュレーションスレッドで処理を行い、結果を待つ。</summary>
    public Task<T> Invoke<T>(Func<EngineEditor, T> action)
    {
        var result = new TaskCompletionSource<T>(TaskCreationOptions.RunContinuationsAsynchronously);
        commands.Add(() =>
        {
            try
            {
                var value = action(new(this));
                Publish();
                result.SetResult(value);
            }
            catch (Exception e)
            {
                result.SetException(e);
            }
        });
        return result.Task;
    }

    /// <summary>number より新しいフレームを待つ。</summary>
    public async Task<RenderedFrame> WaitFrameAsync(long number, CancellationToken cancellation)
    {
        while (true)
        {
            // 先に待ち受けを取ることで、確認と待機の間に描かれたフレームを逃さない。
            var wait = Volatile.Read(ref nextFrame).Task;
            if (frame is { } f && f.Number > number)
                return f;
            await wait.WaitAsync(cancellation);
        }
    }

    /// <summary>number のフレームで画素に写っている物体。そのフレームが古すぎる時は expired。</summary>
    public async Task<(Guid? Node, bool Expired)> PickAsync(long number, int x, int y)
    {
        if (learning?.Watching == true)
            return (null, false);
        if (Find(number) is not { } frame)
            return (null, true);
        if (frame.Joints && JointMarks.Pick(frame.Scene, frame.Camera, x + 0.5, y + 0.5, frame.Width, frame.Height) is { } joint)
            return (joint, false);
        // デバイスを使うのは描画スレッドだけにする。
        var result = new TaskCompletionSource<Guid?>(TaskCreationOptions.RunContinuationsAsynchronously);
        picks.Enqueue((frame, x, y, result));
        changed.Set();
        return (await result.Task.WaitAsync(stop.Token), false);
    }

    /// <summary>画面の範囲で囲んだ物。画像が古くて分からなければ null。</summary>
    public IReadOnlyList<Guid>? PickArea(long number, int x, int y, int x2, int y2) =>
        learning?.Watching == true ? [] : Find(number) is { } frame ? [.. SelectionBoxes.Inside(frame.Scene, frame.Camera, frame.Width, frame.Height, x, y, x2, y2, file => Meshes.Find(file)?.Mesh)] : null;

    /// <summary>
    /// 画面で指した先の、物を置く位置。物を指していれば、その物の上の面の高さ、そうでなければ床(高さ 0)の上で、視線が通る所。
    /// 床の方を向いていなければ null。
    /// </summary>
    public Vector3D? PointAt(long number, int x, int y, Guid? picked)
    {
        if (Find(number) is not { } frame)
            return null;
        var direction = frame.Camera.Direction(x + 0.5, y + 0.5, frame.Width, frame.Height);
        var box = picked is { } id ? SelectionBoxes.Of(frame.Scene, id, file => Meshes.Find(file)?.Mesh) : null;
        var height = box?.Max.Z ?? 0;
        var distance = (height - frame.Camera.Position.Z) / direction.Z;
        var point = double.IsFinite(distance) && distance > 0 ? frame.Camera.Position + direction * distance : (Vector3D?)null;
        // 物の側面を指した時は、視線が上の面の外を通る。その物の上の中央にする。
        if (box is { } b && (point is not { } p || p.X < b.Min.X || p.X > b.Max.X || p.Y < b.Min.Y || p.Y > b.Max.Y))
            return new((b.Min.X + b.Max.X) / 2, (b.Min.Y + b.Max.Y) / 2, b.Max.Z);
        // 値を読み取りやすいように、1 cm の目盛りにそろえる。高さは、面にぴったり合わせたまま。
        return point is { } at ? new(Math.Round(at.X, 2), Math.Round(at.Y, 2), Math.Abs(at.Z - height) < 1e-6 ? height : at.Z) : null;
    }

    private Drawn? Find(long number)
    {
        lock (history)
            return history.FirstOrDefault(h => h.Number == number);
    }

    public void ConfigureRendering(int? fps, double? limit)
    {
        lock (load)
        {
            if (fps is { } f) load.Select(f);
            if (limit is { } l) load.SetLimit(l);
            stats = ReadStats();
        }
        changed.Set();
    }

    public void SetRenderDevice(string id)
    {
        renderDevice = id;
        changed.Set();
    }

    public void Dispose()
    {
        // 計画は、この後に止まる処理へ頼むので、先に止める。
        SwapPlan(null)?.Dispose();
        stop.Cancel();
        changed.Set();
        simulation.Join();
        rendering.Join();
        encoding.Join();
        learning?.Dispose();
        autonomy?.Dispose();
        meter?.Dispose();
        if (meterDevices.IsValueCreated)
            meterDevices.Value.Dispose();
        session.Reset();
    }

    private void Guard(Action loop)
    {
        try
        {
            loop();
        }
        catch (OperationCanceledException) when (stop.IsCancellationRequested)
        {
        }
        catch (Exception e)
        {
            Failed.TrySetResult(e);
        }
    }

    private void Simulate()
    {
        double origin = 0, start = clock.Elapsed.TotalSeconds, rate = 0;
        var pacing = (Run: RunState.Stopped, Scale: 1.0);
        while (true)
        {
            if (recorder is { } r)
            {
                Record(r);
                continue;
            }
            var running = session.State == RunState.Running;
            // 実行中は壁時計に合わせて次のステップまで、それ以外は指示が来るまで待つ。
            var wait = running ? (int)Math.Clamp((start + (session.Time + session.TimeStep - origin) / session.TimeScale - clock.Elapsed.TotalSeconds) * 1000, 0, 50) : replay is null ? -1 : 16;
            if (commands.TryTake(out var command, wait, stop.Token))
                command();
            var now = clock.Elapsed.TotalSeconds;
            if (pacing != (session.State, session.TimeScale))
            {
                pacing = (session.State, session.TimeScale);
                (origin, start, measured, measuredStep, rate) = (session.Time, now, now, session.Step, 0);
                stepsPerSecond = 0;
                Publish();
            }
            if (session.State != RunState.Running)
            {
                Replay();
                continue;
            }
            var target = origin + (now - start) * session.TimeScale;
            // 1回にまとめて進める量を限り、その間に来た指示が待たされないようにする。
            var limit = now + 0.02;
            var before = session.Step;
            while (session.Time + session.TimeStep <= target && clock.Elapsed.TotalSeconds < limit)
                session.Tick();
            if (target - session.Time > 0.25 * session.TimeScale)
                (origin, start) = (session.Time, now);   // 追いつけない分はスロー再生にする。
            if (now - measured >= 0.5)
            {
                rate = (session.Step - measuredStep) / (now - measured);
                (measured, measuredStep, stepsPerSecond) = (now, session.Step, rate);
            }
            // 状態を読み出すのにも時間がかかるので、画面に出せる速さを超えては読まない。計算の結果には影響しない。
            now = clock.Elapsed.TotalSeconds;
            if (session.Step != before && (now - published >= 1.0 / 60 || session.State != RunState.Running))
            {
                Publish();
                published = now;
            }
        }
    }

    /// <summary>記録を見返し始めた時刻と、その時の壁時計。見返していなければ null。</summary>
    private (double From, double Since, double Scale)? replay;

    /// <summary>見返す時刻を、壁時計と時間倍率に合わせて進める。記録の終わりに着いたら、今の表示に戻って止める。</summary>
    private void Replay()
    {
        if (replay is not { } r)
            return;
        var now = clock.Elapsed.TotalSeconds;
        if (r.Scale != session.TimeScale)
            replay = r = (view.ViewTime ?? r.From, now, session.TimeScale);
        var time = r.From + (now - r.Since) * r.Scale;
        var ended = time >= record.Last;
        if (!ended && now - published < 1.0 / 60)
            return;
        if (ended)
            replay = null;
        view = view with { ViewTime = ended ? null : time, Step = session.Step };
        Publish();
        published = now;
    }

    /// <summary>録画を少し進める。時計には合わせず、できるだけ速く計算する。</summary>
    private void Record(Recorder r)
    {
        while (commands.TryTake(out var command))
            command();
        var limit = clock.Elapsed.TotalSeconds + 0.05;
        var (waiting, ended) = r.Advance(() => clock.Elapsed.TotalSeconds >= limit);
        if (ended)
        {
            session.Pause();
            (recorder, stepsPerSecond) = (null, 0);
            var output = view.Output!;
            var halt = session.Halt;
            Publish();
            _ = Finish();
            async Task Finish()
            {
                var error = await r.FinishAsync();
                Report(output.Id, o => o with { Phase = error is null ? OutputPhase.Done : OutputPhase.Failed, Message = error ?? halt });
            }
            return;
        }
        if (waiting && commands.TryTake(out var next, 50, stop.Token))
            next();
        var now = clock.Elapsed.TotalSeconds;
        if (now - published >= 0.1)
        {
            // 描くのを待つ時間があるので、長めの間の平均をとる。
            if (now - measured >= 2)
                (stepsPerSecond, measured, measuredStep) = ((session.Step - measuredStep) / (now - measured), now, session.Step);
            Publish();
            published = now;
        }
    }

    /// <summary>出力の進み具合を変える。別の出力が始まっていたら何もしない。どのスレッドからでも呼べる。</summary>
    private void Report(long id, Func<OutputState, OutputState> change) => commands.Add(() =>
    {
        if (view.Output is { } o && o.Id == id)
        {
            view = view with { Output = change(o) };
            Publish();
        }
    });

    private double published, measured;
    private long measuredStep;
    private double stepsPerSecond;
    private EngineState view = null!;

    private void Publish()
    {
        view ??= state;
        var scene = session.Scene;
        var world = session.Look();
        // 学んだ動きを持つ体が無くなったら（別のシーンを開いた時など）、終える。
        if (autonomy is { FromBodies: true } held && scene.Nodes.Values.All(n => n.Skill is null) && Interlocked.CompareExchange(ref autonomy, null, held) == held)
            _ = Task.Run(held.Dispose);
        autonomy?.Update(scene);
        Remember(world);
        if (view.Selection is { } selected && !scene.Nodes.ContainsKey(selected))
            view = view with { Selection = null };
        if (view.EditingStructure is { } edited && (scene.Nodes.GetValueOrDefault(edited) as SceneGroup)?.Structure is null)
            view = view with { EditingStructure = null };
        if (world is null)
            record.Clear();
        else
            record.Add(session.Time, world with { Approximations = [] });
        // 再生やステップで時刻が進んだら、今の表示に戻る。
        if (world is null || session.State == RunState.Running || session.Step != view.Step)
            (view, replay) = (view with { ViewTime = null }, null);
        view = view with { Replaying = replay is not null };
        // 止まっている間は、選んでいる物の重心の軌跡を出すので、選び直しても作り直す。
        var paused = session.State != RunState.Running;
        var key = (scene, world, view.ViewTime, paused || scene.View.ShowTrail || scene.View.Follow ? view.Selection : null, paused);
        if (key != composed || !ReferenceEquals(key.scene, composed.Scene) || !ReferenceEquals(key.world, composed.World))
        {
            composed = key;
            Compose(scene, world);
        }
        state = view = view with
        {
            Scene = scene, Checks = [.. session.CheckPoints], Halt = session.Halt, TimeStep = session.TimeStep, History = (record.First, record.Last),
            Revision = session.Revision, Run = session.State, Step = session.Step, Time = session.Time, TimeScale = session.TimeScale,
            Dirty = !ReferenceEquals(scene.Nodes, saved.Nodes) || scene.Roots != saved.Roots || scene.Method != saved.Method || scene.Detail != saved.Detail || scene.Gravity != saved.Gravity || scene.Learning != saved.Learning || scene.Checks != saved.Checks, StepsPerSecond = stepsPerSecond, Controls = session.Controls,
            CanUndo = session.History.Undo.Count > 0, CanRedo = session.History.Redo.Count > 0,
        };
        changed.Set();
    }

    /// <summary>画面に出すシーンを作る。</summary>
    private void Compose(Scene scene, WorldView? world)
    {
        if (world is null)
        {
            view = view with { World = null, Shown = scene, ShownSurfaces = null, Trail = null };
            return;
        }
        var time = view.ViewTime ?? session.Time;
        // 過去の時刻を見る時は、覚えた状態を使う。使っている近似の表示は、今のものを出す。
        var seen = view.ViewTime is { } past && record.At(past) is { } then ? then with { Approximations = world.Approximations } : world;
        var shownScene = CameraFollow.Apply(scene, Spacetime.Present(seen.Place(scene), time), view.Selection);
        var surfaces = seen.Surfaces;
        if (scene.View.LightSpeed is not null)
            shownScene = Spacetime.Delayed(shownScene, scene, record, time, Camera.Of(shownScene).Position);
        if (scene.View.ShowTrail && view.Selection is { } chosen && scene.Nodes.ContainsKey(chosen))
        {
            var width = 0.0025 * (shownScene.WorldPose(chosen).Position - Camera.Of(shownScene).Position).Length;
            shownScene = Spacetime.WithTrail(shownScene, scene, record, chosen, time, Math.Max(width, 1e-4), ref surfaces);
        }
        (double, double, double)? trail = null;
        if ((session.State != RunState.Running || scene.View.ShowTrail) && view.Selection is { } traced && scene.Nodes.ContainsKey(traced))
        {
            var camera = Camera.Of(shownScene);
            var pixel = 2 * Math.Tan(camera.Fov / 2) / Math.Max(view.Height, 1);
            var strokes = UniPhys.Core.Trail.Strokes(scene, record, traced, time, camera.Position, pixel);
            if (!strokes.IsEmpty)
            {
                shownScene = shownScene with { Strokes = strokes };
                trail = (UniPhys.Core.Trail.TickInterval(record.Last - record.First), record.Spacing, UniPhys.Core.Trail.InterpolationError(scene, record, traced));
            }
        }
        view = view with { Trail = trail, World = seen, Shown = shownScene, ShownSurfaces = ReferenceEquals(surfaces, seen.Surfaces) ? null : surfaces };
    }

    private void Remember(WorldView? world)
    {
        lock (series)
        {
            if (world is null || series.Count > 0 && session.Step < series[^1].Step)
                series.Clear();
            if (world is null || series.Count > 0 && session.Step == series[^1].Step)
                return;
            series.Add(new(session.Step, session.Time, world with { Surfaces = world.Surfaces.Clear(), Heat = null, Approximations = [] }));
            // 長く動かした時は1つおきに間引き、全体の形を残す。
            const int most = 20_000;
            if (series.Count > most)
            {
                var kept = series.Where((_, i) => i % 2 == 0 || i == most).ToList();
                series.Clear();
                series.AddRange(kept);
            }
        }
    }

    /// <summary>時刻0からの状態の履歴。画面に出した時刻だけを含む。</summary>
    public SeriesRow[] Series()
    {
        lock (series)
            return [.. series];
    }

    private void Render()
    {
        // 画面と画像の大きさが違うと、描くたびにデバイスの領域を取り直すことになるので、出力には別のものを使う。
        RayTracer? output = null;
        // 画面の絵を描くもの。準備が済むまでは、グリッドと軸だけの絵（preview）を出す。
        PreparedTracer? prepared = null;
        RayTracer.GuidePreview? preview = null;
        CameraMonitors? monitors = null;
        var warm = false;
        try
        {
            (Scene? Source, Guid Structure, Scene? Result) isolated = default;
            (object Nodes, Camera Camera, int Width, int Height, long Step, string Device, bool Grid, bool Axes, bool AmbientLight, bool IndirectLight, bool Heat, (double, double)? HeatRange, double? Glow, bool Denoise, (bool, double, Core.Surroundings, (double, double?), double, double, double, string, double) Light, Gizmo? Handle, bool Joints, bool Ready, (Guid?, ImmutableArray<Guid>) Chosen, ImmutableArray<Stroke> Strokes) last = default;
            long number = 0;
            var samples = 0;
            var due = 0.0;
            // 実行中でも、見える物が変わらない間に使い続けるシーンと、その時の歩数。
            (Scene? Scene, long Step) still = default;
            // 足した画の最後の1枚。実行中で物が動かない間、足し終えた後も、選んだ速さで画面へ送り続ける。
            Rendering.Image? latest = null;
            while (!stop.IsCancellationRequested)
            {
                while (picks.TryDequeue(out var p))
                    p.Result.SetResult(prepared?.Tracer?.Pick(p.Frame.Scene, p.Frame.Camera, p.Frame.Width, p.Frame.Height, p.X, p.Y, p.Frame.Surfaces));
                // 静止画と録画は、描画の準備が済んでから描く。準備に失敗した時は、描こうとして、その理由を出力の失敗にする。
                if (prepared?.Preparing != true && outputs.TryPeek(out var job))
                {
                    output ??= new(prepared?.Tracer is not null ? prepared.Accelerator : devices.Accelerator(devices.Devices.First(d => d.Id == renderDevice)), Meshes.Find);
                    if (!job(output))
                        outputs.TryDequeue(out _);
                    changed.Set();   // 残りがあれば、画面を1枚描いた後に待たずに続ける。
                }
                else if (output is not null && state.Output?.Phase != OutputPhase.Working)
                {
                    output.Dispose();
                    output = null;
                }

                var s = state;
                // 進捗表示の間は、学習の実行世界を、普段の視点から映す。
                var watching = learning?.Placed;
                if (watching is not null)
                    s = s with
                    {
                        Shown = watching with { View = s.Scene.View with { ActiveCamera = s.Scene.View.ActiveCamera is { } a && watching.Nodes.ContainsKey(a) ? a : null } },
                        World = null, Selection = null,
                    };
                else if (s.EditingStructure is { } editing)
                {
                    // 同じシーンには同じ写しを使い、止まっている間の描き足しを続ける。
                    if (!ReferenceEquals(isolated.Source, s.Shown) || isolated.Structure != editing)
                        isolated = (s.Shown, editing, Structures.Isolate(s.Shown, editing));
                    s = s with { Shown = isolated.Result! };
                }
                // 学習結果で動かしている間は、普段のシーンの体を、今の姿勢で映す。
                var self = watching is null ? autonomy?.Placed : null;
                if (self is not null)
                    s = s with { Shown = self with { View = s.Scene.View }, World = null };
                // 実行中でも、物の姿勢も表面も温度も変わらなければ、前と同じシーンとみなして、光線を足し続ける（動かない物の影が、ざらつかない）。
                var resting = s.Run == RunState.Running && s.Surfaces is not { Count: > 0 } && s.World?.Heat is null && still.Scene is { } before && SameSight(before, s.Shown);
                if (resting)
                    s = s with { Shown = still.Scene! };
                else
                    still = (s.Shown, s.Step);
                var camera = Camera.Of(s.Shown);
                if (s.PreviewAspect is { } aspect)
                    camera = camera.Contain(s.Width, s.Height, aspect).Contain(aspect, 1, (double)s.Width / s.Height);
                var handle = s.Run == RunState.Running || s.ViewTime is not null ? null : Gizmo.For(s.Shown, s.Selection, s.GizmoMode);
                // 関節の印は、ハンドルと同じく、動かしている間は出さない。
                var joints = s.Run != RunState.Running && s.ViewTime is null && watching is null && self is null;
                // デバイスが変わったら、そのデバイスで準備し直す。
                if (prepared?.Device != renderDevice)
                {
                    var device = devices.Devices.First(d => d.Id == renderDevice);
                    monitors?.Dispose();
                    output?.Dispose();
                    preview?.Dispose();
                    prepared?.Retire();
                    (monitors, output, preview, prepared, warm, renderFailure) = (null, null, null, null, false, null);
                    try
                    {
                        preview = new(devices.Accelerator(device));
                    }
                    catch (Exception e)
                    {
                        Report(e);
                    }
                    Volatile.Write(ref preparingSince, clock.Elapsed.TotalSeconds);
                    prepared = new(device.Id, devices.CreateAccelerator(device), Meshes.Find, () => changed.Set(), logger);
                    // すぐに済む時（CPU や、変換を覚えている GPU）は待って、初めから物体を描く。
                    prepared.Wait(TimeSpan.FromMilliseconds(500));
                }
                var ready = prepared.Tracer is not null;
                if (!prepared.Preparing)
                {
                    Volatile.Write(ref preparingSince, -1);
                    if (prepared.Failure is { } broken)
                        renderFailure = broken;
                }
                var next = ((object)s.Shown.Nodes, camera, s.Width, s.Height, resting ? still.Step : s.Step, renderDevice, s.Scene.View.ShowGrid, s.Scene.View.ShowAxes, s.Scene.View.AmbientLight, s.Scene.View.IndirectLight, s.Scene.View.ShowHeat, s.Scene.View.HeatRange, s.Scene.View.Glow, s.Scene.View.Denoise, (s.Scene.View.AutoExposure, s.Scene.View.ExposureStops, s.Scene.View.Surroundings, (s.Scene.View.SurroundingsLux, s.Scene.View.ClearLux), s.Scene.View.SunElevation, s.Scene.View.SunAzimuth, s.Scene.View.Turbidity, s.Scene.View.SurroundingsImage, s.Scene.View.SurroundingsTurn), handle, joints, ready, (s.Selection, s.AlsoSelected), s.Shown.Strokes);
                // 止まっていて画面が変わらない間は、光線を1画素に1本ずつ足して、輪郭や影を滑らかにする。
                var refine = ready && renderFailure is null && next.Equals(last) && (s.Run != RunState.Running || resting) && s.Output?.Phase != OutputPhase.Working && samples < RayTracer.MostSamples && prepared.Tracer?.Settled != true;
                if (next.Equals(last) && !refine && !(resting && latest is not null))
                {
                    lock (load)
                        stats = ReadStats();
                    changed.WaitOne(200);
                    continue;
                }
                var now = clock.Elapsed.TotalSeconds;
                if (now < due)
                {
                    changed.WaitOne((int)Math.Ceiling((due - now) * 1000));
                    continue;
                }
                // 送るのは 2、4、8 本のように倍になった時だけにする。
                var send = !refine || resting || int.IsPow2(samples + 1);
                if (send && !slots.Wait(0))
                {
                    changed.WaitOne(200);   // 圧縮が1枚終わると起こされる。
                    continue;
                }
                due = Math.Max(due + 1.0 / stats.Fps, now);

                // 選択オブジェクトの枠は、ハンドルと同じく、編集できる時だけ出す。
                (Vector3D, Vector3D)[] boxes = s.Run == RunState.Running || s.ViewTime is not null || s.Selection is not { } primary ? []
                    : [.. s.AlsoSelected.Append(primary).Select(id => SelectionBoxes.Of(s.Shown, id, file => Meshes.Find(file)?.Mesh)).OfType<(Vector3D, Vector3D)>()];
                Volatile.Write(ref drawingSince, clock.Elapsed.TotalSeconds);
                try
                {
                    var reuse = send && recycled.TryTake(out var area) ? area : null;
                    if (next.Equals(last) && !refine)
                    {
                        Show(latest! with { Rgba = (byte[])latest!.Rgba.Clone() }, null, false);
                        continue;
                    }
                    if (refine)
                    {
                        var better = prepared.Tracer!.Refine(samples++, send, s.Shown, camera, s.Width, s.Height, handle, reuse, s.Surfaces, s.World?.Heat, joints, s.Scene.View.Denoise, boxes);
                        if (better is not null)
                        {
                            latest = resting ? better with { Rgba = (byte[])better.Rgba.Clone() } : null;
                            Show(better, null, !resting);
                        }
                        continue;
                    }
                    if (!ready)
                    {
                        // 準備に失敗した時も、グリッドと軸は出して、視点を動かせるようにする。
                        if (preview is not null)
                            Show(preview.Render(s.Shown, camera, s.Width, s.Height, reuse), null, false);
                        else
                            slots.Release();
                        (last, samples) = (next, 0);
                        continue;
                    }
                    latest = null;
                    var tracer = prepared.Tracer!;
                    monitors ??= new(prepared.Accelerator, Meshes.Find);
                    var image = tracer.Render(s.Shown, camera, s.Width, s.Height, handle, reuse, s.Surfaces, s.World?.Heat, joints, s.Scene.View.Denoise, playing: s.Run == RunState.Running, boxes: boxes);
                    (last, samples) = (next, 1);
                    // 最初の1枚はカーネルの準備を含むため、負荷に数えない。
                    var (compute, transfer) = tracer.LastTimes;
                    var extra = monitors.Update(s, s.Surfaces);
                    Show(image, warm ? (compute + extra.Compute, transfer + extra.Transfer) : null, false);
                    (warm, renderFailure) = (true, null);
                }
                catch (Exception e) when (!stop.IsCancellationRequested)
                {
                    // アプリは終えずに理由を画面に出し、画面の内容が変わったら描き直す。
                    Report(e);
                    (last, samples) = (next, int.MaxValue);
                    if (send)
                        slots.Release();
                }
                finally
                {
                    Volatile.Write(ref drawingSince, -1);
                }

                void Show(Rendering.Image drawn, (TimeSpan, TimeSpan)? times, bool refined)
                {
                    lock (history)
                    {
                        history.Enqueue(new(++number, s.Shown, camera, s.Width, s.Height, s.Surfaces, joints));
                        if (history.Count > KeptFrames)
                            history.Dequeue();
                    }
                    drawings.Add(new(number, drawn, s, times, monitors?.Shots ?? [], refined, !refined && prepared.Tracer?.Estimated == true));
                }
            }
        }
        finally
        {
            output?.Dispose();
            monitors?.Dispose();
            preview?.Dispose();
            prepared?.Retire();
        }
    }

    private void Report(Exception e)
    {
        renderFailure = e.Message;
        logger?.LogError(e, "描画に失敗しました");
    }

    /// <summary>2つのシーンが、同じに見えるか。物の内容（姿勢、速度、過去の動き、特性）と、表示の設定と、線が同じ。</summary>
    private static bool SameSight(Scene a, Scene b) => a.View.Equals(b.View) && a.Strokes == b.Strokes && a.Nodes.Count == b.Nodes.Count
        && (ReferenceEquals(a.Nodes, b.Nodes) || a.Nodes.All(n => b.Nodes.TryGetValue(n.Key, out var other) && n.Value.Equals(other)));

    private void Encode()
    {
        foreach (var d in drawings.GetConsumingEnumerable(stop.Token))
        {
            var start = Stopwatch.GetTimestamp();
            var jpeg = ImageEncoder.Jpeg(d.Image);
            foreach (var shot in d.Cameras)
                _ = shot.Jpeg;
            var time = Stopwatch.GetElapsedTime(start);
            recycled.Add(d.Image.Rgba);
            frame = new(d.Number, d.Image.Width, d.Image.Height, d.State.Revision, d.State.Time, jpeg, d.Cameras, d.Estimated);
            Interlocked.Exchange(ref nextFrame, new(TaskCreationOptions.RunContinuationsAsynchronously)).SetResult();
            lock (load)
            {
                if (d.Times is { } t)
                    load.Report(t.Compute.TotalSeconds, t.Transfer.TotalSeconds, time.TotalSeconds);
                if (!d.Refined)
                    shown.Enqueue(clock.Elapsed.TotalSeconds);
                stats = ReadStats();
            }
            slots.Release();
            changed.Set();
        }
    }

    /// <summary>load を lock した中で呼ぶ。</summary>
    private RenderStats ReadStats()
    {
        const double window = 2;
        while (shown.TryPeek(out var t) && clock.Elapsed.TotalSeconds - t > window)
            shown.Dequeue();
        return new(load.Fps, shown.Count / window, load.Occupancy, load.Limit, load.Overloaded, load.Compute, load.Transfer, load.Encode);
    }

    /// <summary>シミュレーションスレッドの中でだけ使える操作。</summary>
    public sealed class EngineEditor(Engine engine)
    {
        public SimulationSession Session => engine.session;
        public EngineState View { get => engine.view ??= engine.state; set => engine.view = value; }

        /// <summary>静止画の保存か録画の途中か。</summary>
        public bool Busy => View.Output?.Phase == OutputPhase.Working;
        /// <summary>記録した動きを、表示している時刻から見返すか、止める。今（記録の終わり）を表示している時は、初めから。</summary>
        public void Replay(bool on)
        {
            var record = engine.record;
            engine.replay = null;
            if (on && Session.State != RunState.Running && record.Last > record.First)
            {
                var from = View.ViewTime is { } t && t < record.Last ? t : record.First;
                engine.replay = (from, engine.clock.Elapsed.TotalSeconds, Session.TimeScale);
                View = View with { ViewTime = from, Step = Session.Step };
            }
            View = View with { Replaying = engine.replay is not null };
        }

        /// <summary>過去の時刻を見る。null なら今に戻る。</summary>
        public void ViewTime(double? time) =>
            View = View with { ViewTime = time is { } t && engine.record.Count > 0 ? Math.Clamp(t, engine.record.First, engine.record.Last) : null, Step = Session.Step };

        public bool Recording => engine.recorder is not null || View.Output is { Kind: OutputKind.Recording, Phase: OutputPhase.Working };

        private OutputState Begin(OutputKind kind, string path)
        {
            var output = new OutputState(++engine.outputId, kind, OutputPhase.Working, 0, path);
            View = View with { Output = output, PreviewAspect = null };
            return output;
        }

        /// <summary>今の状態を画像に保存し始める。物理の状態は読むだけで、変えない。</summary>
        public void SaveStill(string path, int width, int height, int samples)
        {
            var s = View;
            // 学んだ動きで動いている体は、画面と同じく、今の姿勢で撮る。
            if (engine.autonomy?.Placed is { } self)
                s = s with { Shown = self with { View = s.Scene.View }, World = null };
            var output = Begin(OutputKind.Still, path);
            var camera = Camera.Of(s.Shown).Contain(s.Width, s.Height, (double)width / height);
            LargeImage? image = null;
            engine.outputs.Enqueue(tracer =>
            {
                try
                {
                    // 中止したら、残りの帯は描かない。
                    if (engine.state.Output is not { Phase: OutputPhase.Working } o || o.Id != output.Id)
                        return false;
                    image ??= new(s.Shown, camera, width, height, samples, s.Surfaces, heat: s.World?.Heat);
                    var more = image.Next(tracer);
                    var progress = image.Progress * 0.9;
                    engine.Report(output.Id, o => o with { Progress = progress });
                    if (more)
                        return true;
                    _ = Task.Run(() => Write(image.Result));
                }
                catch (Exception e)
                {
                    Fail(e);
                }
                return false;
            });
            engine.changed.Set();

            void Fail(Exception e) => engine.Report(output.Id, o => o with { Phase = OutputPhase.Failed, Message = new($"画像を保存できませんでした: {e.Message}", $"Could not save the image: {e.Message}") });

            void Write(Rendering.Image result)
            {
                try
                {
                    ImageEncoder.Save(result, path);
                    var c = camera;
                    double[] Array(Vector3D v) => [v.X, v.Y, v.Z];
                    var note = new
                    {
                        time = s.ViewTime ?? s.Time, step = s.Step, scene = s.Path, width, height, samplesPerPixel = samples * samples,
                        camera = new { position = Array(c.Position), forward = Array(c.Forward), up = Array(c.Up), fov = c.Fov },
                        approximations = s.World?.Approximations.Select(a => new { target = a.Target.En, limit = a.Limit.En, value = a.Value, bound = a.Bound }).ToArray() ?? [],
                    };
                    File.WriteAllText(path + ".json", JsonSerializer.Serialize(note, new JsonSerializerOptions { WriteIndented = true }));
                    engine.Report(output.Id, o => o with { Phase = OutputPhase.Done, Progress = 1 });
                }
                catch (Exception e)
                {
                    Fail(e);
                }
            }
        }

        /// <summary>今の時刻から録画を始める。始められない時は、その理由を返す。</summary>
        public ValidationError? StartRecording(RecordingSettings settings, string encoder)
        {
            engine.drag = null;
            if (Session.Play() is { } error)
                return error;
            var output = Begin(OutputKind.Recording, settings.Path);
            try
            {
                engine.recorder = new(settings, Session, (View.Width, View.Height), encoder, job =>
                {
                    engine.outputs.Enqueue(job);
                    engine.changed.Set();
                }, progress => engine.Report(output.Id, o => o with { Progress = Math.Max(o.Progress, progress) }), () => engine.commands.Add(() => { }));
                return null;
            }
            catch (Exception e) when (e is IOException or UnauthorizedAccessException or VideoException)
            {
                Session.Pause();
                View = View with { Output = null };
                return new(null, null, new("ファイルに保存できません", "Cannot save the file"));
            }
        }

        /// <summary>録画は、そこまでの動画を残して終える。静止画は保存しない。</summary>
        public void CancelOutput()
        {
            if (!Busy)
                return;
            if (View.Output!.Kind == OutputKind.Still)
                View = View with { Output = null };
            else
                engine.recorder?.Cancel();
        }

        public PolicyRun? TakeAutonomy() => Interlocked.Exchange(ref engine.autonomy, null);

        /// <summary>自律で動かすものを差し替える。前のものは返すので、呼んだ側が捨てる。</summary>
        public PolicyRun? SetAutonomy(PolicyRun run) => Interlocked.Exchange(ref engine.autonomy, run);

        public LearningRun? TakeLearning() => Interlocked.Exchange(ref engine.learning, null);

        /// <summary>学習を差し替える。前のものは返すので、呼んだ側が別のスレッドで捨てる。</summary>
        public LearningRun? SetLearning(LearningRun run) => Interlocked.Exchange(ref engine.learning, run);

        /// <summary>普段のシーン。学習設定の画面を開いている間は、預かっているもの。</summary>
        public Scene MainScene => engine.stashed ?? Session.Scene;

        private static LearningSetup Fresh(Scene main) => new(main with { Learning = null }, UserCode.Template, new());

        /// <summary>学習設定。まだ無ければ、今のシーンを写したユニットと、空のコード。</summary>
        public LearningSetup LearningSetup
        {
            get
            {
                var setup = MainScene.Learning ?? Fresh(MainScene);
                return engine.stashed is null ? setup : setup with { Unit = Session.Scene with { Learning = null } };
            }
        }

        public void SetSetup(LearningSetup setup)
        {
            if (engine.stashed is { } main)
                engine.stashed = main with { Learning = setup };
            else
            {
                // 普段のシーンの物理の状態を変えないよう、そのまま差し替える。
                Session.SetLearning(setup);
            }
        }

        public void OpenLearning()
        {
            if (engine.stashed is not null)
                return;
            var main = Session.Scene;
            main = main with { Learning = main.Learning ?? Fresh(main) };
            engine.drag = null;
            engine.mainHistory = Session.History;
            Session.Load(main.Learning.Unit);
            engine.stashed = main;
            View = View with { Selection = null, EditingUnit = true };
        }

        public void CloseLearning()
        {
            if (engine.stashed is not { } main)
                return;
            var unit = Session.Scene;
            engine.drag = null;
            engine.stashed = null;
            // 何も変えていなければ、ユニットは同じものにする（未保存とみなさないように）。
            Session.Load(main with { Learning = main.Learning! with { Unit = unit with { Learning = null } } });
            Session.History = engine.mainHistory;
            View = View with { Selection = null, EditingUnit = false };
        }

        /// <summary>読み込んだ学習設定に差し替える。開いていれば、編集の対象も読み込んだユニットにする。</summary>
        public void LoadLearning(LearningSetup setup)
        {
            if (engine.stashed is not { } main)
            {
                Session.SetLearning(setup);
                return;
            }
            engine.drag = null;
            engine.stashed = main with { Learning = setup };
            Session.Load(setup.Unit);
            View = View with { Selection = null };
        }

        public void RecopyUnit()
        {
            if (engine.stashed is not { } main)
                return;
            engine.drag = null;
            Session.Load(main with { Learning = null });
            View = View with { Selection = null };
        }

        public void Replace(Scene scene, string? path)
        {
            engine.stashed = null;
            if (TakeLearning() is { } old)
                _ = Task.Run(old.Dispose);
            View = View with { EditingUnit = false };
            Session.Load(scene);
            engine.saved = scene;
            engine.drag = null;
            View = View with { Selection = null, Path = path };
        }

        public void MarkSaved(Scene scene, string path)
        {
            engine.saved = scene;
            View = View with { Path = path };
        }

        /// <summary>シーンを開いた時か最後に保存した時の、カメラの選択と自由カメラに戻す。補助線などの表示は変えない。</summary>
        public void RestoreView()
        {
            var (home, scene) = (engine.saved.View, Session.Scene);
            // そのカメラを消した後なら、自由カメラにする。
            var camera = home.ActiveCamera is { } id && (scene.Nodes.GetValueOrDefault(id) as SceneObject)?.Trait(TraitKeys.Camera) is not null ? home.ActiveCamera : null;
            Session.SetView(scene.View with { ActiveCamera = camera, FreeCamera = home.FreeCamera });
        }

        public EditOutcome? BeginDrag(long number, double x, double y)
        {
            if (engine.learning?.Watching == true || View.Selection is not { } id)
                return null;
            if (engine.Find(number) is not { } frame)
                return null;
            if (GizmoDrag.Begin(View.Shown, id, View.GizmoMode, frame.Camera, x, y, frame.Width, frame.Height, View.Snap) is not { } drag)
                return null;
            if (!Session.CanEdit)
                return new(EditStatus.NotEditable);
            var node = Session.Scene.Nodes[id];
            if (Session.State == RunState.Paused && SceneEditor.Apply(Session.Scene, new SceneEdit.SetPose(id, node.Pose)).RequiresReset)
                return new(EditStatus.ResetRequired);
            engine.drag = drag;
            engine.dragRecorded = false;
            engine.dragFrom = Session.Scene;
            engine.poser = View.GizmoMode == GizmoMode.Scale ? null : JointPoser.Of(Session.Scene, id, View.GizmoMode == GizmoMode.Rotate, file => engine.Meshes.Find(file)?.Mesh);
            return new(EditStatus.Applied);
        }

        public EditOutcome? ContinueDrag(double x, double y)
        {
            if (engine.drag is not { } drag || drag.Update(x, y) is not { } edit)
                return null;
            var outcome = Session.Edit(engine.poser?.To(drag.Target, drag.Spin) ?? Together(drag.Node, edit), Session.Revision, record: !engine.dragRecorded);
            engine.dragRecorded |= outcome.Status == EditStatus.Applied;
            return outcome;
        }

        /// <summary>
        /// まとめて選んでいれば、ほかの物にも、つかんだ物と同じ分の移動、回転、拡縮を加える。回転と拡縮は、それぞれの物の位置を中心にする。
        /// ドラッグを始めた時の値から毎回計算するので、誤差は積み重ならない。
        /// </summary>
        private SceneEdit Together(Guid target, SceneEdit edit)
        {
            var from = engine.dragFrom!;
            // つかんだ物と同じ物の中にある物は、二重に動かさない。
            bool Under(Guid id, Guid root) => from.Subtree(root).Any(n => n.Id == id);
            var chosen = View.AlsoSelected.Where(id => from.Nodes.ContainsKey(id)).ToList();
            var others = chosen.Where(id => !Under(id, target) && !Under(target, id) && !chosen.Any(o => o != id && Under(id, o))).ToList();
            if (others.Count == 0)
                return edit;
            var moved = SceneEditor.Apply(from, edit).Scene;
            var (before, after) = (from.WorldPose(target), moved.WorldPose(target));
            var shift = after.Position - before.Position;
            var spin = after.Rotation * before.Rotation.Conjugate();
            var edits = new List<SceneEdit> { edit };
            foreach (var id in others)
            {
                var node = from.Nodes[id];
                var world = from.WorldPose(id);
                var parent = node.Parent is { } p ? from.WorldPose(p) : Pose.Identity;
                edits.Add(new SceneEdit.SetPose(id, parent.Inverse() * new Pose(world.Position + shift, (spin * world.Rotation).Normalized())));
                if (node is SceneObject o && from.Nodes[target] is SceneObject a && moved.Nodes[target] is SceneObject b && a.Scale != b.Scale)
                    edits.Add(new SceneEdit.SetScale(id, new(o.Scale.X * b.Scale.X / a.Scale.X, o.Scale.Y * b.Scale.Y / a.Scale.Y, o.Scale.Z * b.Scale.Z / a.Scale.Z)));
            }
            return new SceneEdit.Batch([.. edits]);
        }

        public void EndDrag() => engine.drag = null;

        public void CancelDrag()
        {
            if (engine.drag is not { } drag)
                return;
            engine.drag = null;
            var edits = new List<SceneEdit>();
            foreach (var before in engine.dragFrom!.Nodes.Values)
            {
                if (Session.Scene.Nodes.GetValueOrDefault(before.Id) is not { } now || now == before)
                    continue;
                edits.Add(new SceneEdit.SetPose(before.Id, before.Pose));
                if (before is not SceneObject o)
                    continue;
                edits.Add(new SceneEdit.SetScale(o.Id, o.Scale));
                // つながった関節の、時刻0の角度も戻す。
                if (o.Trait(TraitKeys.Joint) is { } joint)
                    edits.AddRange(joint.Values.Where(v => ((SceneObject)now).Trait(TraitKeys.Joint)?.Values[v.Key] != v.Value).Select(v => new SceneEdit.SetProperty(o.Id, TraitKeys.Joint, v.Key, v.Value)));
            }
            Session.Edit(new SceneEdit.Batch([.. edits]), Session.Revision, record: false);
            if (engine.dragRecorded)
                Session.DropUndo();
        }
    }
}
