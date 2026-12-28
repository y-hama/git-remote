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
    private const double MinLineWidth = 0.25, MaxLineWidth = 4;
    /// <summary>模様の見える向きへ回す時間（秒）。</summary>
    private const double GlideSeconds = 4;
    private static readonly IReadOnlyList<ShapeChoice> Catalog = [.. Shapes.Catalog.Select(c => new ShapeChoice { Kind = c.Kind, Dimension = c.Dimension, Name = c.Name })];

    private readonly Lock gate = new();
    private readonly SemaphoreSlim changed = new(0, 1);
    private Scene scene = Scene.Default;
    private Camera camera = Camera.Home;
    private Look look = Look.For(Scene.Default.Shape);
    private Clock clock = new(false, 1, 0, 0);
    private (int Width, int Height) size = (960, 640);
    private long revision;
    private string notice = "";

    public Latest<Frame> Frames { get; } = new();
    public Latest<State> States { get; } = new();

    /// <summary>線と色の見せ方。</summary>
    private sealed record Look(double LineShare, double LineWidth, string Coloring)
    {
        /// <summary>線の少ない図形は1色、多い図形は輪ごとの色で始める。</summary>
        public static Look For(Shape shape) => new(1, 1, shape.Dimension > 4 ? shape.Values[0].Key : Backend.Coloring.Plain);
    }

    private static double Now => Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency;

    /// <summary>デモを開いて、時刻 0 から再生する。</summary>
    public void Open(Scene opened)
    {
        lock (gate)
        {
            Show(opened);
            clock = new(true, 1, 0, Now);
            Touch();
        }
    }

    private void Show(Scene shown)
    {
        scene = shown;
        look = Look.For(shown.Shape);
        camera = Start;
    }

    /// <summary>この場面を見始める視点。</summary>
    private Camera Start => scene.FrontView ? Camera.Front : Camera.Home;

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
                    MoveCamera.Types.Kind.Home => Start,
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
                if (p.HasFlatView)
                    camera = camera with { Parallel = p.FlatView };
                break;
            case Command.KindOneofCase.ResetPose:
                scene = scene with { Motion = scene.Motion.StartingAt(scene.Home) };
                clock = clock.With(now, time: 0);
                break;
            case Command.KindOneofCase.StopSpins:
                scene = scene with { Motion = scene.Motion.Stopped(time) };
                break;
            case Command.KindOneofCase.ShowSymmetric:
                if (time + GlideSeconds > Clock.MaxTime)
                    throw new ArgumentException("時刻が上限に近いため、先に時刻を戻す");
                scene = scene with
                {
                    Motion = scene.Motion.GlideTo(scene.Shape.Symmetric.Pose, time, time + GlideSeconds),
                    Projection = scene.Projection with { Perspective = false },
                };
                camera = Camera.Front;
                clock = clock.With(now, playing: true, rate: clock.Rate > 0 ? null : 1);
                break;
            case Command.KindOneofCase.Shape:
                Show(Scene.For(Shapes.Create(command.Shape.Kind, command.Shape.Dimension)));
                clock = new(false, 1, 0, now);
                break;
            case Command.KindOneofCase.Look:
                var l = command.Look;
                if (l.HasColoring && !Coloring.Choices(scene.Shape).Any(c => c.Key == l.Coloring))
                    throw new ArgumentException($"色の決め方「{l.Coloring}」は無い");
                look = new(l.HasLineShare ? Within(l.LineShare, 0, 1, "線の割合") : look.LineShare,
                    l.HasLineWidth ? Within(l.LineWidth, MinLineWidth, MaxLineWidth, "線の太さ") : look.LineWidth,
                    l.HasColoring ? l.Coloring : look.Coloring);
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
            Look style;
            Clock c;
            (int Width, int Height) pixels;
            long version;
            string message;
            lock (gate)
                (s, view, style, c, pixels, version, message) = (scene, camera, look, clock, size, revision, notice);
            var time = c.At(started);
            var image = renderer.Render(Wires(s, view, style, time, out var points, out var scale), view, pixels.Width, pixels.Height);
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
                States.Publish(Describe(s, view, style, points, scale, c, version, time, frameMs, rate, message));
            }
            shown = version;
        }
    }

    private static List<Wire> Wires(Scene s, Camera view, Look style, double time, out double[][] turned, out (double Low, double High) scale)
    {
        var shape = s.Shape;
        var pose = s.Motion.At(time);
        turned = [.. shape.Vertices.Select(v => Rotation.Apply(pose, v))];
        var points = turned.Select(p => s.Projection.Apply(p)).Select(p => new Vector3((float)p[0], (float)p[1], (float)p[2])).ToArray();
        var (colors, low, high) = Coloring.Paint(shape, style.Coloring, turned);
        scale = (low, high);
        // 線が多いほど細くし、間の隙間を残す。点は、線が集まっても見分けられる大きさにする。
        var radius = (float)(Math.Clamp(0.009 * Math.Pow(32.0 / shape.Edges.Count, 0.4), 0.001, 0.009) * style.LineWidth);
        var wires = shape.Edges.Take(shape.EdgeCount(style.LineShare)).Select(e => new Wire(points[e.A], points[e.B], radius, colors[e.A], colors[e.B])).ToList();
        var ball = (float)Math.Clamp(0.022 * Math.Pow(16.0 / points.Length, 0.25), 0.012, 0.022);
        // 遠近なしの時は、点を手前に出しても写る位置は変わらない。線に埋もれず、模様の対称も崩れない。
        var front = view.Parallel ? view.Forward * -3 : Vector3.Zero;
        wires.AddRange(points.Select((p, i) => Wire.Ball(p + front, Math.Max(ball, radius * 1.3f), Vector3.Lerp(colors[i], Vector3.One, 0.35f))));
        return wires;
    }

    private static double[] Axis(int dimension) => [1, .. new double[dimension - 1]];

    private State Describe(Scene s, Camera view, Look style, double[][] points, (double Low, double High) scale, Clock c, long version, double time, double frameMs, double rate, string message)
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
                MinLineWidth = MinLineWidth, MaxLineWidth = MaxLineWidth,
            },
            Kind = s.Shape.Kind, FlatView = view.Parallel, Symmetric = s.Shape.Symmetric.Name,
            ShownEdges = s.Shape.EdgeCount(style.LineShare), LineShare = style.LineShare, LineWidth = style.LineWidth, Coloring = style.Coloring,
            Shadow = new()
            {
                Now = Core.Shadow.Length(points, Axis(s.Shape.Dimension), s.Shape.EdgeLength),
                Mean = s.Shape.ShadowAverage.Mean, Error = s.Shape.ShadowAverage.Error, Directions = s.Shape.ShadowAverage.Directions,
            },
        };
        state.Shapes.AddRange(Catalog);
        state.Colorings.AddRange(Backend.Coloring.Choices(s.Shape).Select(c => new Contracts.Coloring { Key = c.Key, Name = c.Name }));
        if (style.Coloring != Backend.Coloring.Plain)
        {
            state.Scale = new() { Low = scale.Low, High = scale.High };
            state.Scale.Colors.AddRange(Backend.Coloring.ScaleColors);
        }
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
