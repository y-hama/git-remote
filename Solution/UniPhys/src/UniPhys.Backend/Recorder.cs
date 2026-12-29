using System.Collections.Concurrent;
using System.Collections.Immutable;
using UniPhys.Core;
using UniPhys.Recording;
using UniPhys.Rendering;

namespace UniPhys.Backend;

public enum OutputKind { Still, Recording }

public enum OutputPhase { Working, Done, Failed }

/// <summary>静止画の保存や録画の進み具合。終わった後も、次を始めるまで残す。</summary>
/// <param name="Progress">0〜1。</param>
/// <param name="Message">失敗した理由や、途中で終わった理由。</param>
public sealed record OutputState(long Id, OutputKind Kind, OutputPhase Phase, double Progress, string Path, LocalizedText? Message = null);

/// <param name="CsvPath">物理量の時系列も書く時のパス。</param>
/// <param name="Samples">1画素の1辺を分ける数。</param>
/// <param name="Guides">シーンで表示している補助線を含めるか。</param>
/// <param name="Keys">動画の時刻 [s] と視点。空なら、今のカメラで撮る。</param>
public sealed record RecordingSettings(string Path, string? CsvPath, double Duration, double Speed, int Width, int Height, int Fps, int Samples, bool Guides, bool English, ImmutableArray<(double Time, FreeCamera Camera)> Keys);

/// <summary>
/// 録画1回分。シミュレーションスレッドが Advance を呼び、フレームの時刻ごとの状態を作る。
/// 描画は渡された queue の先（描画スレッド）、動画への書き込みは専用のスレッドで行う。
/// </summary>
/// <remarks>
/// 物理の刻みは録画のために変えない。フレームの時刻が2つのステップの間にある時は、見た目だけを間で補う。
/// 録画の fps によって計算の結果が変わらないようにするため。
/// </remarks>
public sealed class Recorder
{
    /// <summary>描いてから書き終えるまでに、同時に持つ画像の数。</summary>
    private const int ahead = 3;

    private readonly RecordingSettings settings;
    private readonly RecordingPlan plan;
    private readonly SimulationSession session;
    private readonly Scene scene;
    private readonly (int Width, int Height) window;
    private readonly CameraPath? path;
    private readonly Action<Func<RayTracer, bool>> queue;
    private readonly Action<double> report;
    private readonly Action wake;
    private readonly SeriesWriter? series;
    private readonly SemaphoreSlim slots = new(ahead);
    private readonly BlockingCollection<Image> images = [];
    private readonly ConcurrentBag<byte[]> recycled = [];
    private readonly Task writing;
    private readonly double shutter;
    private SeriesRow before;
    private long written = -1;
    private int next;
    /// <summary>露光の間に撮る時刻の数。</summary>
    private const int ShutterSteps = 16;
    /// <summary>次のフレームの露光の間に、ここまでに撮った物の様子。</summary>
    private readonly List<(WorldView? World, double Time)> exposed = [];
    private volatile bool cancelled;
    private volatile Exception? failure;

    /// <param name="session">再生を始められる状態にしてあるもの。</param>
    /// <param name="window">画面の描画領域の大きさ。ここに見えている範囲を、すべて画像に入れる。</param>
    /// <param name="queue">描画スレッドで行う処理を渡す。処理は、続きがあれば true を返す。</param>
    /// <param name="wake">書き込みが進み、次のフレームを作れるようになった時に呼ぶ。</param>
    public Recorder(RecordingSettings settings, SimulationSession session, (int Width, int Height) window, string encoder, Action<Func<RayTracer, bool>> queue, Action<double> report, Action wake)
    {
        (this.settings, this.session, this.window, this.queue, this.report, this.wake) = (settings, session, window, queue, report, wake);
        plan = new(session.Time, settings.Duration, settings.Speed, settings.Fps);
        var view = session.Scene.View;
        scene = session.Scene with { View = settings.Guides ? view : view with { ShowGrid = false, ShowAxes = false } };
        path = settings.Keys.IsEmpty ? null : new(settings.Keys);
        before = Now();
        // 露光時間は、カメラを持つ物から撮る時だけある（道筋で撮る時は一瞬）。
        shutter = path is null ? Camera.Of(before.World?.Place(scene) ?? scene).ExposureTime : 0;
        var video = new VideoWriter(settings.Path, settings.Width, settings.Height, settings.Fps, encoder);
        try
        {
            series = settings.CsvPath is { } csv ? SeriesWriter.Create(csv, scene, before.World, settings.English) : null;
        }
        catch
        {
            video.Dispose();
            throw;
        }
        writing = Task.Factory.StartNew(() => Write(video), TaskCreationOptions.LongRunning);
    }

    private SeriesRow Now() => new(session.Step, session.Time, session.Look());

    public void Cancel() => cancelled = true;

    /// <summary>until を過ぎるまで計算を進める。書き込みを待っていて進められない時は Waiting、続きが無くなれば Ended。</summary>
    public (bool Waiting, bool Ended) Advance(Func<bool> until)
    {
        while (!until())
        {
            if (cancelled || failure is not null || session.State != RunState.Running)
                return (false, true);
            var target = next < plan.Frames ? plan.TimeOf(next) : plan.End;
            // 露光時間があるカメラは、フレームの時刻で終わる露光の間の時刻を順に撮る。露光は、フレームの間隔より長くはならない。
            var open = next < plan.Frames ? Math.Min(shutter, plan.TimeOf(1) - plan.TimeOf(0)) : 0;
            var parts = open > 0 ? ShutterSteps : 1;
            target -= open * (parts - 1 - exposed.Count) / parts;
            // 刻みの倍数の時刻は、丸め誤差によらず、ちょうど着いたとみなす。
            var tolerance = 1e-9 * session.TimeStep + 1e-15 * Math.Abs(target);
            if (session.Time < target - tolerance)
            {
                if (session.Time + session.TimeStep >= target - tolerance)
                    before = Now();
                session.Tick();
                continue;
            }
            if (next >= plan.Frames)
            {
                Record(Now());
                return (false, true);
            }
            var last = exposed.Count == parts - 1;
            if (last && !slots.Wait(0))
                return (true, false);
            var now = Now();
            var exact = Math.Abs(now.Time - target) <= tolerance;
            var world = exact || now.World is null || before.World is null ? now.World
                : WorldView.Between(before.World, now.World, Math.Clamp((target - before.Time) / (now.Time - before.Time), 0, 1));
            // 動画の中の時刻。カメラの道筋は、この時刻で決める。
            exposed.Add((world, (double)next / plan.Fps - (parts - exposed.Count - 1) * open / parts / settings.Speed));
            if (!last)
                continue;
            Record(exact ? now : before);
            Draw([.. exposed]);
            exposed.Clear();
            next++;
        }
        return (false, false);
    }

    /// <summary>これ以上フレームを作らないことを伝え、動画が完成するまで待つ。止まった理由があれば返す。</summary>
    public async Task<LocalizedText?> FinishAsync()
    {
        queue(_ =>
        {
            images.CompleteAdding();
            return false;
        });
        await writing;
        series?.Dispose();
        if (failure is VideoException)
            return new($"動画を作れませんでした: {failure.Message}", $"Could not create the video: {failure.Message}");
        if (failure is not null)
            return new($"書き込めませんでした: {failure.Message}", $"Could not write: {failure.Message}");
        return null;
    }

    private void Record(SeriesRow row)
    {
        // 1ステップの間に何枚も撮る時は、同じ状態を繰り返し書かない。
        if (series is null || row.Step == written)
            return;
        written = row.Step;
        try
        {
            series.Add(row);
        }
        // 計算のスレッドで呼ぶので、CSV のどんな失敗も録画の失敗にとどめ、計算は止めない。
        catch (Exception e)
        {
            failure ??= e;
        }
    }

    private void Draw(IReadOnlyList<(WorldView? World, double Time)> times)
    {
        var moments = times.Select(t =>
        {
            var placed = t.World?.Place(scene) ?? scene;
            var camera = (path is null ? Camera.Of(CameraFollow.Apply(scene, placed, null)) : Camera.Of(path.At(Math.Max(0, t.Time)))).Contain(window.Width, window.Height, (double)settings.Width / settings.Height);
            return new LargeImage.Moment(placed, camera, t.World?.Surfaces, t.World?.Heat);
        }).ToList();
        var (progress, frame) = ((next + 1.0) / plan.Frames, (uint)next);
        LargeImage? image = null;
        queue(tracer =>
        {
            try
            {
                image ??= new(moments, settings.Width, settings.Height, settings.Samples, recycled.TryTake(out var bytes) ? bytes : null, shot: frame);
                if (failure is null && image.Next(tracer))
                    return true;
                images.Add(image.Result);
                report(progress);
            }
            catch (Exception e)
            {
                failure ??= e;
                slots.Release();
            }
            return false;
        });
    }

    private void Write(VideoWriter video)
    {
        using var _ = video;
        try
        {
            foreach (var image in images.GetConsumingEnumerable())
            {
                if (failure is null)
                    try
                    {
                        video.Write(image.Rgba);
                    }
                    catch (Exception e)
                    {
                        failure ??= e;
                    }
                recycled.Add(image.Rgba);
                slots.Release();
                wake();
            }
            if (failure is null)
                video.Finish();
        }
        catch (Exception e)
        {
            failure ??= e;
        }
    }
}
