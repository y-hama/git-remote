using System.Collections.Concurrent;
using System.Diagnostics;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Rendering;

namespace UniPhys.Backend;

/// <summary>ある瞬間の全状態の写し。不変なので、描画や配信がそのまま読める。</summary>
public sealed record EngineState(Scene Scene, long Revision, RunState Run, long Step, double Time, double TimeStep, double TimeScale)
{
    public Guid? Selection { get; init; }
    public GizmoMode GizmoMode { get; init; }
    public int Width { get; init; } = 1280;
    public int Height { get; init; } = 720;
    public bool Dirty { get; init; }
    public string? Path { get; init; }
    public double StepsPerSecond { get; init; }
}

public sealed record EncodedLayer(long Version, byte[] Data);

public sealed record RenderedFrame(long Number, int Width, int Height, long Revision, double Time, EncodedLayer Image, EncodedLayer Guides, EncodedLayer Gizmo);

/// <summary>描画についての数値の写し。</summary>
public sealed record RenderStats(int SelectedFps, int CurrentFps, double ActualFps, double Occupancy, double Limit, bool Overloaded);

/// <summary>
/// シミュレーションと描画のスレッドを持つ。状態を変えられるのはシミュレーションスレッドだけで、
/// 変更は Invoke で順番に行い、描画は State の写しだけを読む。
/// </summary>
public sealed class Engine : IDisposable
{
    private const int KeptFrames = 8;

    private readonly ComputeDevices devices;
    private readonly BlockingCollection<Action> commands = [];
    private readonly CancellationTokenSource stop = new();
    private readonly Thread simulation, rendering;
    private readonly SimulationSession session = new(Scene.Create(SceneScale.Normal));
    private readonly FrameGovernor governor = new();
    private readonly AutoResetEvent changed = new(false);
    private readonly Queue<(long Number, IdBuffer Ids, Camera Camera)> history = new();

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
        saved = session.Scene;
        renderDevice = devices.DeviceFor(DeviceRole.Rendering).Id;
        state = new(session.Scene, session.Revision, session.State, 0, 0, session.TimeStep, 1);
        stats = ReadStats(0);
        simulation = new(() => Guard(Simulate)) { IsBackground = true, Name = "Simulation" };
        rendering = new(() => Guard(Render)) { IsBackground = true, Name = "Rendering" };
        simulation.Start();
        rendering.Start();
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

    public Guid? Pick(long number, int x, int y, out bool expired)
    {
        lock (history)
        {
            var entry = history.FirstOrDefault(h => h.Number == number);
            expired = entry.Ids is null;
            return entry.Ids?.At(x, y);
        }
    }

    public void ConfigureRendering(int? fps, double? limit)
    {
        lock (governor)
        {
            if (fps is { } f) governor.Select(f);
            if (limit is { } l) governor.SetLimit(l);
            stats = ReadStats(stats.ActualFps);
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
        var clock = Stopwatch.StartNew();
        double origin = 0, start = 0, rate = 0, measured = 0;
        long measuredStep = 0;
        var pacing = (Run: RunState.Stopped, Scale: 1.0);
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
            if (session.Step != before)
                Publish();
        }
    }

    private double stepsPerSecond;
    private EngineState view = null!;

    private void Publish()
    {
        view ??= state;
        var scene = session.Scene;
        if (view.Selection is { } selected && !scene.Nodes.ContainsKey(selected))
            view = view with { Selection = null };
        state = view = view with
        {
            Scene = scene, Revision = session.Revision, Run = session.State, Step = session.Step, Time = session.Time, TimeScale = session.TimeScale,
            Dirty = !ReferenceEquals(scene.Nodes, saved.Nodes) || scene.Roots != saved.Roots, StepsPerSecond = stepsPerSecond,
        };
        changed.Set();
    }

    private void Render()
    {
        var clock = Stopwatch.StartNew();
        RayTracer? tracer = null;
        try
        {
            string? device = null;
            (object Nodes, Camera Camera, int Width, int Height, long Step, string Device) imageKey = default;
            object? guideKey = null, gizmoKey = null;
            EncodedLayer? image = null, guides = null, gizmo = null;
            long number = 0, version = 0;
            var due = 0.0;
            var frames = new Queue<double>();
            while (!stop.IsCancellationRequested)
            {
                var s = state;
                var camera = Camera.Of(s.Scene);
                var handle = s.Run == RunState.Running ? null : Gizmo.For(s.Scene, s.Selection, s.GizmoMode);
                var nextImage = ((object)s.Scene.Nodes, camera, s.Width, s.Height, s.Step, renderDevice);
                var nextGuide = (nextImage, s.Scene.View.ShowGrid, s.Scene.View.ShowAxes);
                var nextGizmo = (handle, handle is null ? null : camera, s.Width, s.Height);
                if (nextImage.Equals(imageKey) && nextGuide.Equals(guideKey) && nextGizmo.Equals(gizmoKey))
                {
                    UpdateActual(frames, clock.Elapsed.TotalSeconds);
                    changed.WaitOne(200);
                    continue;
                }

                var begin = clock.Elapsed.TotalSeconds;
                if (begin < due)
                    Thread.Sleep(TimeSpan.FromSeconds(due - begin));
                begin = clock.Elapsed.TotalSeconds;
                int fps;
                lock (governor)
                {
                    // 負荷が変わる条件（大きさ、物の増減、デバイス）では、fps を選び直す。
                    if (s.Width != imageKey.Width || s.Height != imageKey.Height || nextImage.renderDevice != imageKey.Device
                        || (s.Step == imageKey.Step && !ReferenceEquals(s.Scene.Nodes, imageKey.Nodes) && s.Scene.Nodes.Count != lastCount))
                        governor.Restart();
                    lastCount = s.Scene.Nodes.Count;
                    fps = governor.Current;
                }
                due = Math.Max(due + 1.0 / fps, begin);

                var warmingUp = device != nextImage.renderDevice;
                if (warmingUp)
                {
                    tracer?.Dispose();
                    device = nextImage.renderDevice;
                    tracer = new(devices.Accelerator(devices.Devices.First(d => d.Id == device)), Meshes.Find);
                }
                IdBuffer ids;
                Rendering.Image? rawImage = null, rawGuides = null, rawGizmo = null;
                var drawStart = clock.Elapsed.TotalSeconds;
                if (!nextGuide.Equals(guideKey))
                {
                    // 補助線は物体の奥行きを使うため、物体と続けて描く。
                    (rawImage, ids) = tracer!.RenderScene(s.Scene, camera, s.Width, s.Height);
                    rawGuides = s.Scene.View is { ShowGrid: false, ShowAxes: false } ? null : tracer.RenderGuides(s.Scene, camera, s.Width, s.Height);
                    lastIds = ids;
                }
                if (!nextGizmo.Equals(gizmoKey) && handle is not null)
                    rawGizmo = tracer!.RenderGizmo(handle, camera, s.Width, s.Height);
                var drawEnd = clock.Elapsed.TotalSeconds;

                if (!nextImage.Equals(imageKey))
                    image = new(++version, ImageEncoder.Jpeg(rawImage!));
                if (!nextGuide.Equals(guideKey))
                    guides = new(++version, rawGuides is null ? [] : ImageEncoder.Png(rawGuides));
                if (!nextGizmo.Equals(gizmoKey))
                    gizmo = new(++version, rawGizmo is null ? [] : ImageEncoder.Png(rawGizmo));
                (imageKey, guideKey, gizmoKey) = (nextImage, nextGuide, nextGizmo);

                number++;
                lock (history)
                {
                    history.Enqueue((number, lastIds!, camera));
                    if (history.Count > KeptFrames)
                        history.Dequeue();
                }
                frame = new(number, s.Width, s.Height, s.Revision, s.Time, image!, guides!, gizmo!);
                Interlocked.Exchange(ref nextFrame, new(TaskCreationOptions.RunContinuationsAsynchronously)).SetResult();

                // 最初の1枚はカーネルの準備を含むため、負荷の判定に使わない。
                if (!warmingUp)
                    lock (governor)
                        governor.Report(drawEnd - drawStart, drawEnd);
                frames.Enqueue(drawEnd);
                UpdateActual(frames, drawEnd);
            }
        }
        finally
        {
            tracer?.Dispose();
        }
    }

    private int lastCount;
    private IdBuffer? lastIds;

    private void UpdateActual(Queue<double> frames, double now)
    {
        while (frames.TryPeek(out var t) && now - t > 2)
            frames.Dequeue();
        lock (governor)
            stats = ReadStats(frames.Count / 2.0);
    }

    private RenderStats ReadStats(double actual) =>
        new(governor.Selected, governor.Current, actual, governor.Occupancy, governor.Limit, governor.Overloaded);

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
            Camera? camera;
            int width, height;
            lock (engine.history)
            {
                var entry = engine.history.FirstOrDefault(h => h.Number == number);
                if (entry.Ids is null)
                    return null;
                (camera, width, height) = (entry.Camera, entry.Ids.Width, entry.Ids.Height);
            }
            if (GizmoDrag.Begin(Session.Scene, id, View.GizmoMode, camera, x, y, width, height) is not { } drag)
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
