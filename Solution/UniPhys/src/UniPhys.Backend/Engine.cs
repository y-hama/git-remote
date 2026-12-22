using System.Collections.Concurrent;
using System.Diagnostics;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;
using UniPhys.Rendering;

namespace UniPhys.Backend;

/// <summary>ある瞬間の全状態の写し。不変なので、描画や配信がそのまま読める。</summary>
public sealed record EngineState(Scene Scene, long Revision, RunState Run, long Step, double Time, double TimeStep, double TimeScale)
{
    /// <summary>物理で動いた物体を今の位置に置いたシーン。画面に出すのはこちらで、Scene は時刻0の設定のままである。</summary>
    public Scene Shown { get; init; } = Scene;
    /// <summary>動いた物体の状態。まだ動かしていなければ null。</summary>
    public WorldView? World { get; init; }
    /// <summary>計算を続けられずに止まった理由。</summary>
    public LocalizedText? Halt { get; init; }
    public Guid? Selection { get; init; }
    public GizmoMode GizmoMode { get; init; }
    public int Width { get; init; } = 1280;
    public int Height { get; init; } = 720;
    public bool Dirty { get; init; }
    public string? Path { get; init; }
    public double StepsPerSecond { get; init; }
}

public sealed record RenderedFrame(long Number, int Width, int Height, long Revision, double Time, byte[] Jpeg);

/// <summary>描画についての数値の写し。時間は1枚あたり [s]。</summary>
public sealed record RenderStats(int Fps, double ActualFps, double Occupancy, double Limit, bool Overloaded, double Compute, double Transfer, double Encode);

/// <summary>
/// シミュレーション、描画、圧縮のスレッドを持つ。状態を変えられるのはシミュレーションスレッドだけで、
/// 変更は Invoke で順番に行い、描画は State の写しだけを読む。
/// </summary>
public sealed class Engine : IDisposable
{
    private const int KeptFrames = 8;

    /// <summary>選択とハンドル操作のために覚えておく、描いた時の条件。</summary>
    private sealed record Drawn(long Number, Scene Scene, Camera Camera, int Width, int Height, IReadOnlyDictionary<Guid, Surface>? Surfaces);

    private sealed record Drawing(long Number, Rendering.Image Image, EngineState State, (TimeSpan Compute, TimeSpan Transfer)? Times);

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

    private volatile EngineState state;
    private volatile RenderedFrame? frame;
    private volatile RenderStats stats;
    private volatile string renderDevice;
    private TaskCompletionSource nextFrame = new(TaskCreationOptions.RunContinuationsAsynchronously);
    private Scene saved;
    private GizmoDrag? drag;
    private Pose dragPose;
    private Vector3D dragScale;

    public Engine(ComputeDevices devices, MeshStore meshes)
    {
        this.devices = devices;
        Meshes = meshes;
        session = new(Scene.Create(SceneScale.Normal), scene => new SceneWorld(scene, devices.AcceleratorFor(DeviceRole.Physics), path => meshes.Find(path)?.Mesh,
            createField: scene.Method == ElasticMethod.Mpm ? (accelerator, bodies, spins, size, outlines) => new MpmField(accelerator, bodies, spins, size, outlines) : null));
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
        if (Find(number) is not { } frame)
            return (null, true);
        // デバイスを使うのは描画スレッドだけにする。
        var result = new TaskCompletionSource<Guid?>(TaskCreationOptions.RunContinuationsAsynchronously);
        picks.Enqueue((frame, x, y, result));
        changed.Set();
        return (await result.Task.WaitAsync(stop.Token), false);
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
        stop.Cancel();
        changed.Set();
        simulation.Join();
        rendering.Join();
        encoding.Join();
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
        double origin = 0, start = clock.Elapsed.TotalSeconds, rate = 0, measured = 0;
        long measuredStep = 0;
        var pacing = (Run: RunState.Stopped, Scale: 1.0);
        var published = 0.0;
        while (true)
        {
            var running = session.State == RunState.Running;
            // 実行中は壁時計に合わせて次のステップまで、それ以外は指示が来るまで待つ。
            var wait = running ? (int)Math.Clamp((start + (session.Time + session.TimeStep - origin) / session.TimeScale - clock.Elapsed.TotalSeconds) * 1000, 0, 50) : -1;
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
                continue;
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

    private double stepsPerSecond;
    private EngineState view = null!;

    private void Publish()
    {
        view ??= state;
        var scene = session.Scene;
        var world = session.Look();
        if (view.Selection is { } selected && !scene.Nodes.ContainsKey(selected))
            view = view with { Selection = null };
        state = view = view with
        {
            Scene = scene, World = world, Halt = session.Halt, TimeStep = session.TimeStep,
            Shown = world is null ? scene : ReferenceEquals(scene, view.Scene) && ReferenceEquals(world, view.World) ? view.Shown : world.Place(scene),
            Revision = session.Revision, Run = session.State, Step = session.Step, Time = session.Time, TimeScale = session.TimeScale,
            Dirty = !ReferenceEquals(scene.Nodes, saved.Nodes) || scene.Roots != saved.Roots || scene.Method != saved.Method || scene.Gravity != saved.Gravity, StepsPerSecond = stepsPerSecond,
        };
        changed.Set();
    }

    private void Render()
    {
        RayTracer? tracer = null;
        try
        {
            (object Nodes, Camera Camera, int Width, int Height, long Step, string Device, bool Grid, bool Axes, bool AmbientLight, Gizmo? Handle) last = default;
            long number = 0;
            var due = 0.0;
            while (!stop.IsCancellationRequested)
            {
                while (picks.TryDequeue(out var p))
                    p.Result.SetResult(tracer!.Pick(p.Frame.Scene, p.Frame.Camera, p.Frame.Width, p.Frame.Height, p.X, p.Y, p.Frame.Surfaces));

                var s = state;
                var camera = Camera.Of(s.Shown);
                var handle = s.Run == RunState.Running ? null : Gizmo.For(s.Shown, s.Selection, s.GizmoMode);
                var next = ((object)s.Shown.Nodes, camera, s.Width, s.Height, s.Step, renderDevice, s.Scene.View.ShowGrid, s.Scene.View.ShowAxes, s.Scene.View.AmbientLight, handle);
                if (next.Equals(last))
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
                if (!slots.Wait(0))
                {
                    changed.WaitOne(200);   // 圧縮が1枚終わると起こされる。
                    continue;
                }
                due = Math.Max(due + 1.0 / stats.Fps, now);

                var warmingUp = tracer is null || last.Device != next.renderDevice;
                if (warmingUp)
                {
                    tracer?.Dispose();
                    tracer = new(devices.Accelerator(devices.Devices.First(d => d.Id == next.renderDevice)), Meshes.Find);
                }
                var image = tracer!.Render(s.Shown, camera, s.Width, s.Height, handle, recycled.TryTake(out var bytes) ? bytes : null, s.World?.Surfaces);
                last = next;
                lock (history)
                {
                    history.Enqueue(new(++number, s.Shown, camera, s.Width, s.Height, s.World?.Surfaces));
                    if (history.Count > KeptFrames)
                        history.Dequeue();
                }
                // 最初の1枚はカーネルの準備を含むため、負荷に数えない。
                drawings.Add(new(number, image, s, warmingUp ? null : tracer.LastTimes));
            }
        }
        finally
        {
            tracer?.Dispose();
        }
    }

    private void Encode()
    {
        foreach (var d in drawings.GetConsumingEnumerable(stop.Token))
        {
            var start = Stopwatch.GetTimestamp();
            var jpeg = ImageEncoder.Jpeg(d.Image);
            var time = Stopwatch.GetElapsedTime(start);
            recycled.Add(d.Image.Rgba);
            frame = new(d.Number, d.Image.Width, d.Image.Height, d.State.Revision, d.State.Time, jpeg);
            Interlocked.Exchange(ref nextFrame, new(TaskCreationOptions.RunContinuationsAsynchronously)).SetResult();
            lock (load)
            {
                if (d.Times is { } t)
                    load.Report(t.Compute.TotalSeconds, t.Transfer.TotalSeconds, time.TotalSeconds);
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

        public void Replace(Scene scene, string? path)
        {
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

        public EditOutcome? BeginDrag(long number, double x, double y)
        {
            if (View.Selection is not { } id)
                return null;
            if (engine.Find(number) is not { } frame)
                return null;
            if (GizmoDrag.Begin(View.Shown, id, View.GizmoMode, frame.Camera, x, y, frame.Width, frame.Height) is not { } drag)
                return null;
            if (!Session.CanEdit)
                return new(EditStatus.NotEditable);
            var node = Session.Scene.Nodes[id];
            if (Session.State == RunState.Paused && SceneEditor.Apply(Session.Scene, new SceneEdit.SetPose(id, node.Pose)).RequiresReset)
                return new(EditStatus.ResetRequired);
            engine.drag = drag;
            (engine.dragPose, engine.dragScale) = (node.Pose, (node as SceneObject)?.Scale ?? Vector3D.One);
            return new(EditStatus.Applied);
        }

        public EditOutcome? ContinueDrag(double x, double y) => engine.drag?.Update(x, y) is { } edit ? Session.Edit(edit, Session.Revision) : null;

        public void EndDrag() => engine.drag = null;

        public void CancelDrag()
        {
            if (engine.drag is not { } drag)
                return;
            engine.drag = null;
            var edits = new List<SceneEdit> { new SceneEdit.SetPose(drag.Node, engine.dragPose) };
            if (Session.Scene.Nodes.GetValueOrDefault(drag.Node) is SceneObject)
                edits.Add(new SceneEdit.SetScale(drag.Node, engine.dragScale));
            Session.Edit(new SceneEdit.Batch([.. edits]), Session.Revision);
        }
    }
}
