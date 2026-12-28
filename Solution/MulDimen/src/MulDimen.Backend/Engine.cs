using System.Diagnostics;
using System.Numerics;
using Google.Protobuf;
using MulDimen.Contracts;
using MulDimen.Core;
using MulDimen.Rendering;
using Projection = MulDimen.Core.Projection;

namespace MulDimen.Backend;

/// <summary>見ている物の状態を持ち、変わった時と再生中に描いて配る。</summary>
public sealed class Engine(ComputeDevice device, ILogger<Engine> logger, IHostApplicationLifetime lifetime) : BackgroundService
{
    private const double FramesPerSecond = 30, StatusInterval = 0.1;
    /// <summary>1秒に1回転。これより速いと、30fps では回る向きが分かりにくい。</summary>
    private const double MaxSpeed = 2 * Math.PI;
    private const int MaxPixels = 3840 * 2160;
    private const float WireRadius = 0.009f;
    private static readonly Vector3 WireColor = new(0.45f, 0.88f, 0.84f);

    private readonly Lock gate = new();
    private readonly SemaphoreSlim changed = new(0, 1);
    private Scene scene = Scene.Default;
    private Camera camera = Camera.Home;
    private Clock clock = new(false, 1, 0, 0);
    private (int Width, int Height) size = (960, 640);
    private long revision;
    private string notice = "";

    public Latest<Frame> Frames { get; } = new();
    public Latest<State> States { get; } = new();

    private static double Now => Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency;

    /// <summary>デモを開いて、時刻 0 から再生する。</summary>
    public void Open(Scene opened)
    {
        lock (gate)
        {
            scene = opened;
            clock = new(true, 1, 0, Now);
            Touch();
        }
    }

    public void Notify(string message)
    {
        lock (gate)
        {
            notice = message;
            Touch();
        }
    }

    public Reply Apply(Command command)
    {
        lock (gate)
        {
            try
            {
                Change(command);
            }
            catch (ArgumentException e)
            {
                return new() { Message = e.Message, Revision = revision };
            }
            Touch();
            return new() { Applied = true, Revision = revision };
        }
    }

    private void Change(Command command)
    {
        var now = Now;
        var time = clock.At(now);
        switch (command.KindCase)
        {
            case Command.KindOneofCase.Resize:
                var (width, height) = (command.Resize.Width, command.Resize.Height);
                if (width < 16 || height < 16 || width > 16384 || height > 16384)
                    throw new ArgumentException($"画像の大きさ {width}×{height} は使えない");
                var shrink = Math.Min(1, Math.Sqrt(MaxPixels / ((double)width * height)));
                size = ((int)(width * shrink), (int)(height * shrink));
                break;
            case Command.KindOneofCase.Camera:
                var move = command.Camera;
                var unit = 1.0 / Math.Min(size.Width, size.Height);
                float dx = (float)Finite(move.Dx * unit), dy = (float)Finite(move.Dy * unit);
                camera = move.Kind switch
                {
                    MoveCamera.Types.Kind.Orbit => camera.Orbit(dx, dy),
                    MoveCamera.Types.Kind.Pan => camera.Pan(dx, dy),
                    MoveCamera.Types.Kind.Zoom => camera.Zoom((float)Math.Clamp(move.Dx, -20, 20)),
                    MoveCamera.Types.Kind.Home => Camera.Home,
                    _ => throw new ArgumentException("視点の操作の種類が無い"),
                };
                break;
            case Command.KindOneofCase.Turn:
                var turn = command.Turn;
                scene = scene with { Motion = scene.Motion.Turn(turn.A, turn.B, Finite(turn.Radians), time) };
                break;
            case Command.KindOneofCase.DragPose:
                if (scene.Shape.Dimension < 4)
                    throw new ArgumentException("4次元以上の図形だけの操作");
                var perPixel = Math.PI / Math.Min(size.Width, size.Height);
                scene = scene with
                {
                    Motion = scene.Motion.Turn(0, 3, Finite(command.DragPose.Dx * perPixel), time)
                        .Turn(2, 3, Finite(command.DragPose.Dy * perPixel), time),
                };
                break;
            case Command.KindOneofCase.Spin:
                var spin = command.Spin;
                scene = scene with { Motion = scene.Motion.WithSpeed(spin.A, spin.B, Within(spin.RadiansPerSecond, -MaxSpeed, MaxSpeed, "回る速さ"), time) };
                break;
            case Command.KindOneofCase.Playback:
                var play = command.Playback;
                clock = clock.With(now,
                    play.HasPlaying ? play.Playing : null,
                    play.HasRate ? Within(play.Rate, 0, Clock.MaxRate, "再生の速さ") : null,
                    play.HasTime ? Within(play.Time, 0, Clock.MaxTime, "時刻") : null);
                break;
            case Command.KindOneofCase.Projection:
                var p = command.Projection;
                scene = scene with
                {
                    Projection = new(p.HasPerspective ? p.Perspective : scene.Projection.Perspective,
                        p.HasDistance ? Within(p.Distance, Projection.MinDistance, Projection.MaxDistance, "投影の視点の距離") : scene.Projection.Distance),
                };
                break;
            case Command.KindOneofCase.ResetPose:
                scene = scene with { Motion = scene.Motion.Aligned() };
                clock = clock.With(now, time: 0);
                break;
            default:
                throw new ArgumentException("操作の種類が無い");
        }
    }

    private static double Finite(double value) => Within(value, -1e6, 1e6, "値");

    private static double Within(double value, double min, double max, string name) =>
        value >= min && value <= max ? value : throw new ArgumentException($"{name}は {min:0.##} から {max:0.##} まで（指定は {value:0.##}）");

    private void Touch()
    {
        revision++;
        if (changed.CurrentCount == 0)
            changed.Release();
    }

    protected override Task ExecuteAsync(CancellationToken stop) =>
        // 描画は長く続く計算なので、専用のスレッドで行う。
        Task.Factory.StartNew(() => Run(stop), stop, TaskCreationOptions.LongRunning, TaskScheduler.Default);

    private void Run(CancellationToken stop)
    {
        try
        {
            using var renderer = new WireRenderer(device);
            Loop(renderer, stop);
        }
        catch (OperationCanceledException) when (stop.IsCancellationRequested)
        {
        }
        catch (Exception e)
        {
            // 描画が止まったまま画面だけ動き続けないよう、記録して終える。
            logger.LogCritical(e, "描画のスレッドが異常終了した");
            Environment.ExitCode = 1;
            lifetime.StopApplication();
        }
    }

    private void Loop(WireRenderer renderer, CancellationToken stop)
    {
        long number = 0, shown = -1;
        double next = Now, told = 0, frameMs = 0, rate = 0, previous = 0;
        while (true)
        {
            // 止まっている間は、何かが変わるまで描かない。再生中は、決まった間隔で描く。
            bool playing;
            lock (gate)
                playing = clock.Playing;
            if (!playing && Volatile.Read(ref revision) == shown)
            {
                changed.Wait(stop);
                previous = 0;
            }
            var wait = next - Now;
            if (wait > 0)
                stop.WaitHandle.WaitOne(TimeSpan.FromSeconds(wait));
            stop.ThrowIfCancellationRequested();
            var started = Now;
            next = Math.Max(next + 1 / FramesPerSecond, started);

            Scene s;
            Camera view;
            Clock c;
            (int Width, int Height) pixels;
            long version;
            string message;
            lock (gate)
                (s, view, c, pixels, version, message) = (scene, camera, clock, size, revision, notice);
            var time = c.At(started);
            var image = renderer.Render(Wires(s, time), view, pixels.Width, pixels.Height);
            var jpeg = ImageEncoder.Jpeg(image);
            Frames.Publish(new()
            {
                Number = ++number, Width = image.Width, Height = image.Height, Revision = version, Time = time,
                Jpeg = UnsafeByteOperations.UnsafeWrap(jpeg),
            });
            var ended = Now;
            frameMs = frameMs == 0 ? (ended - started) * 1000 : frameMs * 0.9 + (ended - started) * 100;
            if (previous > 0)
                rate = rate == 0 ? 1 / (started - previous) : rate * 0.9 + 0.1 / (started - previous);
            previous = started;
            // 数字が読めるように、再生中の知らせは1秒に10回までにする。
            if (version != shown || ended - told >= StatusInterval)
            {
                told = ended;
                States.Publish(Describe(s, c, version, time, frameMs, rate, message));
            }
            shown = version;
        }
    }

    private static List<Wire> Wires(Scene s, double time)
    {
        var pose = s.Motion.At(time);
        var points = s.Shape.Vertices.Select(v =>
        {
            var p = s.Projection.Apply(Rotation.Apply(pose, v));
            return new Vector3((float)p[0], (float)p[1], (float)p[2]);
        }).ToArray();
        return [.. s.Shape.Edges.Select(e => new Wire(points[e.A], points[e.B], WireRadius, WireColor))];
    }

    private State Describe(Scene s, Clock c, long version, double time, double frameMs, double rate, string message)
    {
        var state = new State
        {
            Revision = version, Shape = s.Shape.Name, Dimension = s.Shape.Dimension,
            Vertices = s.Shape.Vertices.Count, Edges = s.Shape.Edges.Count,
            Perspective = s.Projection.Perspective, Distance = s.Projection.Distance,
            Playing = c.Playing, Rate = c.Rate, Time = time,
            Device = device.Name, FrameMs = frameMs, FramesPerSecond = rate, Notice = message,
            Limits = new()
            {
                MinDistance = Projection.MinDistance, MaxDistance = Projection.MaxDistance,
                MaxSpeed = MaxSpeed, MaxRate = Clock.MaxRate, MaxTime = Clock.MaxTime,
            },
        };
        foreach (var (a, b) in Axes.Planes(s.Shape.Dimension))
            state.Planes.Add(new Contracts.Plane { A = a, B = b, Name = Axes.Name(a) + Axes.Name(b), RadiansPerSecond = s.Motion.Speed(a, b) });
        return state;
    }

    public override void Dispose()
    {
        changed.Dispose();
        base.Dispose();
    }
}
