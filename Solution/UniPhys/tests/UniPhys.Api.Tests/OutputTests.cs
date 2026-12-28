using System.Diagnostics;
using System.Globalization;
using Grpc.Core;
using SkiaSharp;
using UniPhys.Contracts;
using Status = UniPhys.Contracts.Status;

namespace UniPhys.Api.Tests;

/// <summary>静止画、録画、CSV。</summary>
public sealed class OutputTests : IDisposable
{
    private readonly Backend backend = new();
    private readonly DirectoryInfo folder = Directory.CreateTempSubdirectory("uniphys");
    private readonly CancellationTokenSource timeout = new(TimeSpan.FromSeconds(28));

    public void Dispose()
    {
        timeout.Dispose();
        backend.Dispose();
        folder.Delete(true);
    }

    private string File(string name) => Path.Combine(folder.FullName, name);

    private async Task<StatusData> Wait(Func<StatusData, bool> condition)
    {
        using var call = backend.Stream.Status(new(), cancellationToken: timeout.Token);
        await foreach (var status in call.ResponseStream.ReadAllAsync(timeout.Token))
            if (condition(status))
                return status;
        throw new InvalidOperationException("配信が終わった");
    }

    private async Task<OutputData> Finished() => (await Wait(s => s.Output is { Phase: not OutputPhaseData.OutputWorking })).Output;

    private static EditItem Set(string id, string trait, string property, Value value) => new() { SetProperty = new() { Id = id, Trait = trait, Property = property, Value = value } };

    /// <summary>x の向きに動く、剛体の球。</summary>
    private async Task<string> AddMovingBall(double speed = 2)
    {
        var id = await backend.AddShape();
        var result = await backend.Edit(false, new EditItem { AddTrait = new() { Id = id, Trait = "dynamics" } }, Set(id, "dynamics", "model", new() { Text = "rigid" }),
            Set(id, "dynamics", "velocity", new() { Vector = new() { X = speed } }), Set(id, "shape", "radius", new() { Real = 2 }));
        Assert.Equal(Status.Applied, result.Status);
        // 同じ速さで飛び続けることを確かめるので、空気の抵抗を無くす。
        Assert.Equal(Status.Applied, (await backend.Edit(false, new EditItem { SetMedium = new() { Temperature = 288.15, Viscosity = 1e-3 } })).Status);
        // 物の写る画素を数えるので、背景は暗くする。
        await backend.View.SetViewAsync(new() { AmbientLight = true, Surroundings = UniPhys.Contracts.Surroundings.None, ShowGrid = false, ShowAxes = false, Width = 160, Height = 90 });
        return id;
    }

    private static double[][] Rows(string path) => [.. System.IO.File.ReadLines(path).Skip(1).Select(l => l.Split(',').Select(v => double.Parse(v, CultureInfo.InvariantCulture)).ToArray())];

    private static string Run(string program, params string[] arguments)
    {
        using var process = Process.Start(new ProcessStartInfo(program, arguments) { RedirectStandardOutput = true })!;
        var text = process.StandardOutput.ReadToEnd();
        process.WaitForExit();
        Assert.Equal(0, process.ExitCode);
        return text.Trim();
    }

    /// <summary>動画の長さ、fps、大きさが指定どおりで、各フレームに、その時刻の位置の物体が写る。CSV には計算した時刻の値が入る。</summary>
    [Fact]
    public async Task Recording_has_the_requested_length_and_every_frame_shows_its_own_time()
    {
        const double duration = 0.07, speed = 20;
        await AddMovingBall(speed);
        // 1ステップの倍数にならない間隔で撮る。動画の1秒に 0.07 秒ずつ進める。
        var result = await backend.Output.StartRecordingAsync(new() { Path = File("a"), Duration = duration, Speed = duration, Width = 320, Height = 240, Fps = 24, Samples = 1, Csv = true });
        Assert.Equal(Status.Applied, result.Status);
        var output = await Finished();
        Assert.Equal((OutputPhaseData.OutputDone, File("a.mp4")), (output.Phase, output.Path));
        Assert.Equal("320,240,24/1,24", Run("ffprobe", "-v", "error", "-count_frames", "-show_entries", "stream=width,height,r_frame_rate,nb_read_frames", "-of", "csv=p=0", output.Path));
        Assert.Equal(1.0, double.Parse(Run("ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", output.Path), CultureInfo.InvariantCulture), 1e-6);

        Run("ffmpeg", "-v", "error", "-i", output.Path, File("%02d.png"));
        var centers = Enumerable.Range(1, 24).Select(i => Center(File($"{i:00}.png"))).ToArray();
        // 同じ速さで動くので、どのフレームの間でも、画面の上を同じだけ動く（遠近の分だけ、ゆっくり変わる）。
        var moves = centers.Zip(centers.Skip(1), (a, b) => (b - a).Length).ToArray();
        Assert.InRange(moves.Average(), 1, 5);
        Assert.All(moves.Zip(moves.Skip(1)), m => Assert.InRange(m.Second - m.First, -0.25, 0.25));

        var state = await Wait(s => s.State == RunStateData.RunPaused);
        Assert.InRange(state.Time, duration - 1e-9, duration + state.TimeStep);
        var rows = Rows(File("a.csv"));
        var times = Enumerable.Range(0, 24).Select(i => (int)Math.Floor(duration * i / 24 / state.TimeStep + 1e-6)).Append((int)Math.Ceiling(duration / state.TimeStep - 1e-6)).Distinct().Select(n => n * state.TimeStep).ToArray();
        Assert.Equal(times.Length, rows.Length);
        for (var i = 0; i < rows.Length; i++)
        {
            Assert.Equal(times[i], rows[i][0], 1e-12);
            Assert.Equal(speed * rows[i][0], rows[i][22], 1e-9);   // 位置 X（時刻と、系全体の 21 列の次）
        }
    }

    private readonly record struct Point(double X, double Y)
    {
        public static Point operator -(Point a, Point b) => new(a.X - b.X, a.Y - b.Y);
        public double Length => Math.Sqrt(X * X + Y * Y);
    }

    private static Point Center(string file)
    {
        using var image = SKBitmap.Decode(file);
        double x = 0, y = 0, count = 0;
        for (var j = 0; j < image.Height; j++)
            for (var i = 0; i < image.Width; i++)
                if (image.GetPixel(i, j).Green > 40)
                    (x, y, count) = (x + i, y + j, count + 1);
        Assert.True(count > 100);
        return new(x / count, y / count);
    }

    [Fact]
    public async Task Cancelled_recording_keeps_the_part_already_recorded()
    {
        await AddMovingBall();
        await backend.Output.StartRecordingAsync(new() { Path = File("a"), Duration = 1000, Speed = 1, Width = 160, Height = 90, Fps = 30, Samples = 1 });
        await Wait(s => s.Time > 0.2);
        Assert.Equal(Status.Invalid, (await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Reset })).Status);
        // 録画の途中で見え方が変わらないよう、カメラの値も変えられない。
        var scene = await backend.Scene.GetSceneAsync(new());
        Assert.Equal(Status.Invalid, (await backend.Scene.EditAsync(new() { BaseRevision = scene.Revision, Edits = { new EditItem { SetProperty = new() { Id = scene.Nodes[0].Id, Trait = "camera", Property = "fov", Value = new() { Real = 1 } } } } })).Status);
        await backend.Output.CancelAsync(new());
        Assert.Equal(OutputPhaseData.OutputDone, (await Finished()).Phase);
        Assert.InRange(int.Parse(Run("ffprobe", "-v", "error", "-count_frames", "-show_entries", "stream=nb_read_frames", "-of", "csv=p=0", File("a.mp4"))), 5, 10_000);
        Assert.Equal(Status.Applied, (await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Reset })).Status);
    }

    [Fact]
    public async Task Still_has_the_requested_size_keeps_shapes_and_does_not_touch_the_state()
    {
        await AddMovingBall();
        await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Step });
        var before = await Wait(s => s.Step == 1);
        Assert.Equal(Status.Applied, (await backend.Output.SaveStillAsync(new() { Path = File("s"), Width = 360, Height = 640, Samples = 2 })).Status);
        Assert.Equal(OutputPhaseData.OutputDone, (await Finished()).Phase);
        using var image = SKBitmap.Decode(File("s.png"));
        Assert.Equal((360, 640), (image.Width, image.Height));
        var inside = (from y in Enumerable.Range(0, 640) from x in Enumerable.Range(0, 360) where image.GetPixel(x, y).Green > 40 select (x, y)).ToArray();
        var (wide, tall) = (inside.Max(p => p.x) - inside.Min(p => p.x), inside.Max(p => p.y) - inside.Min(p => p.y));
        Assert.InRange(wide - tall, -2, 2);
        Assert.Contains("\"time\"", await System.IO.File.ReadAllTextAsync(File("s.png.json"), timeout.Token));
        var after = await Wait(s => s.Output.Phase == OutputPhaseData.OutputDone);
        Assert.Equal((before.Step, before.Time, before.Physics, before.State), (after.Step, after.Time, after.Physics, after.State));
    }

    /// <summary>CSV の最後の行は、画面に出ている値と同じになる。</summary>
    [Fact]
    public async Task Exported_csv_matches_the_displayed_values()
    {
        Assert.Equal(Status.Invalid, (await backend.Output.ExportCsvAsync(new() { Path = File("c") })).Status);
        var id = await AddMovingBall();
        await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Play });
        await Wait(s => s.Time > 0.2);
        await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Pause });
        var shown = await Wait(s => s.State == RunStateData.RunPaused);
        Assert.Equal(Status.Applied, (await backend.Output.ExportCsvAsync(new() { Path = File("c") })).Status);
        var head = System.IO.File.ReadLines(File("c.csv")).First();
        Assert.Contains($"sphere ({id}) 位置 X [m]", head);
        var rows = Rows(File("c.csv"));
        Assert.Equal(0, rows[0][0]);
        Assert.Equal((shown.Time, shown.Physics.KineticEnergy, shown.Physics.EnergyError), (rows[^1][0], rows[^1][1], rows[^1][9]));
        Assert.True(rows.Zip(rows.Skip(1)).All(p => p.First[0] < p.Second[0]));
    }

    [Fact]
    public async Task Output_is_refused_while_running_and_when_the_file_cannot_be_written()
    {
        await AddMovingBall();
        Assert.Equal(Status.Invalid, (await backend.Output.SaveStillAsync(new() { Path = Path.Combine(File("none"), "s"), Width = 64, Height = 64, Samples = 1 })).Status);
        await backend.Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Play });
        Assert.Equal(Status.Invalid, (await backend.Output.SaveStillAsync(new() { Path = File("s"), Width = 64, Height = 64, Samples = 1 })).Status);
        Assert.Equal(Status.Invalid, (await backend.Output.StartRecordingAsync(new() { Path = File("r"), Duration = 1, Speed = 1, Width = 64, Height = 64, Fps = 30, Samples = 1 })).Status);
        Assert.Empty(folder.GetFiles());
    }
}
