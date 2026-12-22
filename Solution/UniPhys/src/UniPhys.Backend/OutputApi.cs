using System.Collections.Immutable;
using Grpc.Core;
using UniPhys.Contracts;
using UniPhys.Core;
using UniPhys.Recording;

namespace UniPhys.Backend;

/// <summary>静止画、録画、CSV をファイルに出す。</summary>
public sealed class OutputApi(Engine engine) : OutputService.OutputServiceBase
{
    private const int MaxSide = 7680;

    public override async Task<OutputOptions> GetOptions(Empty request, ServerCallContext context)
    {
        // 初めて調べる時は FFmpeg を動かすので、時間がかかる。
        var encoder = await Task.Run(() => VideoWriter.Encoder);
        var s = engine.State;
        return new() { Encoder = encoder ?? "", WindowWidth = s.Width, WindowHeight = s.Height };
    }

    public override Task<CameraKey> GetCamera(Empty request, ServerCallContext context)
    {
        var c = engine.State.Scene.View.FreeCamera;
        return Task.FromResult(new CameraKey { Target = c.Target.ToProto(), Distance = c.Distance, Azimuth = c.Azimuth, Elevation = c.Elevation, Fov = c.Fov });
    }

    public override Task<Result> SetPreview(PreviewRequest request, ServerCallContext context) => engine.Invoke(e =>
    {
        e.View = e.View with { PreviewAspect = request.Aspect is > 0.05 and < 20 && !e.Busy ? request.Aspect : null };
        return new Result();
    });

    public override Task<Result> SaveStill(StillRequest r, ServerCallContext context)
    {
        Check(r.Width, r.Height, r.Samples, MaxSide);
        var path = Extend(r.Path, r.Jpeg ? ".jpg" : ".png");
        if (!Writable(path))
            return Task.FromResult(CannotSave);
        return engine.Invoke(e =>
        {
            if (e.Busy)
                return Occupied;
            if (e.Session.State == RunState.Running)
                return Mapping.Invalid(new("一時停止してから保存してください", "Pause before saving"));
            e.SaveStill(path, r.Width, r.Height, r.Samples);
            return new();
        });
    }

    public override async Task<Result> StartRecording(RecordRequest r, ServerCallContext context)
    {
        Check(r.Width, r.Height, r.Samples, 3840);
        if (!(double.IsFinite(r.Duration) && r.Duration > 0 && double.IsFinite(r.Speed) && r.Speed > 0) || r.Fps is < 1 or > 120)
            throw new ArgumentOutOfRangeException(nameof(r));
        if (r.Duration / r.Speed * r.Fps is < 0.5 or > 1e6)
            return Mapping.Invalid(new("動画の長さが短すぎるか、長すぎます", "The video would be too short or too long"), "duration");
        var encoder = await Task.Run(() => VideoWriter.Encoder);
        if (encoder is null)
            return Mapping.Invalid(new("録画には FFmpeg が必要です。インストールしてから、起動し直してください", "Recording needs FFmpeg. Install it and restart"));
        var path = Extend(r.Path, ".mp4");
        if (!Writable(path))
            return CannotSave;
        var keys = r.Keys.Select(k => (k.Time, new FreeCamera(k.Target.ToCore(), k.Distance, k.Azimuth, k.Elevation, k.Fov))).ToImmutableArray();
        if (keys.Any(k => !(double.IsFinite(k.Time) && k.Item2.Target.IsFinite && k.Item2.Distance > 0 && double.IsFinite(k.Item2.Distance + k.Item2.Azimuth + k.Item2.Elevation) && k.Item2.Fov is > 0 and < Math.PI)))
            throw new ArgumentOutOfRangeException(nameof(r));
        var settings = new RecordingSettings(path, r.Csv ? Path.ChangeExtension(path, ".csv") : null, r.Duration, r.Speed, r.Width, r.Height, r.Fps, r.Samples, r.Guides, r.English, keys);
        return await engine.Invoke(e =>
        {
            if (e.Busy)
                return Occupied;
            if (e.Session.State == RunState.Running)
                return Mapping.Invalid(new("一時停止してから録画してください", "Pause before recording"));
            return e.StartRecording(settings, encoder) is { } error ? new EditOutcome(EditStatus.Invalid, error).ToProto() : new();
        });
    }

    public override Task<Result> Cancel(Empty request, ServerCallContext context) => engine.Invoke(e =>
    {
        e.CancelOutput();
        return new Result();
    });

    public override Task<Result> ExportCsv(CsvRequest request, ServerCallContext context)
    {
        var rows = engine.Series();
        if (rows.Length == 0)
            return Task.FromResult(Mapping.Invalid(new("まだ値がありません。再生してから出力してください", "No data yet. Play the simulation first")));
        try
        {
            using var writer = SeriesWriter.Create(Extend(request.Path, ".csv"), engine.State.Scene, rows[0].World, request.English);
            foreach (var row in rows)
                writer.Add(row);
            return Task.FromResult(new Result());
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            return Task.FromResult(CannotSave);
        }
    }

    private static Result CannotSave => Mapping.Invalid(new("ファイルに保存できません", "Cannot save the file"));
    private static Result Occupied => Mapping.Invalid(new("画像の保存か録画の途中です", "An image or a recording is still in progress"));

    private static void Check(int width, int height, int samples, int side)
    {
        if (width < 16 || height < 16 || width > side || height > side || width % 2 != 0 || height % 2 != 0 || samples is not (1 or 2 or 4))
            throw new ArgumentOutOfRangeException(nameof(width));
    }

    private static string Extend(string file, string extension)
    {
        var path = Path.GetFullPath(file);
        return path.EndsWith(extension, StringComparison.OrdinalIgnoreCase) ? path : path + extension;
    }

    /// <summary>時間をかけて描いた後で失敗しないよう、書けるかを先に確かめる。すでにあるファイルの中身は変えない。</summary>
    private static bool Writable(string path)
    {
        try
        {
            var exists = File.Exists(path);
            File.Open(path, FileMode.OpenOrCreate, FileAccess.Write).Dispose();
            if (!exists)
                File.Delete(path);
            return true;
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            return false;
        }
    }
}
