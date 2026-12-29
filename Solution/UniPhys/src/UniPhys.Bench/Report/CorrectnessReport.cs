using System.Diagnostics;
using System.Globalization;
using System.Text.Json;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;
using UniPhys.Recording;
using UniPhys.Rendering;

namespace UniPhys.Bench;

/// <summary>
/// 正しさを見るだけで確かめる1ページを作る。確かめ（D-364）を持つシーンを計算し、動画、計算と基準の線、
/// 理論との比較を、1つの HTML にまとめる。どのシーンを載せ、どう撮るかは report.json で指定し、コードには書かない。
/// </summary>
public static class CorrectnessReport
{
    private const int Width = 480, Height = 360, Fps = 30;

    /// <param name="Follow">追いかける物の名前。null なら、シーンの視点のまま。</param>
    /// <param name="From">撮り始める時刻 [s]。</param>
    /// <param name="Seconds">撮る長さ（シミュレーションの時間）[s]。</param>
    /// <param name="Speed">動画の速さ（1 が実時間、0.1 は 10 倍ゆっくり）。</param>
    public sealed record Shot(string Title, double From, double Seconds, double Speed, string? Follow = null, double? Distance = null, double? Azimuth = null, double? Elevation = null);

    /// <param name="Notes">確かめの名前ごとの、わかっている原因。</param>
    public sealed record Entry(string Scene, string Title, string About, double Duration, double Drive, Shot[] Shots, Dictionary<string, string> Notes, string? Note = null);

    public sealed record Settings(Entry[] Scenes, string TheoryNote);

    public static void Run(string output)
    {
        var here = Path.Combine(AppContext.BaseDirectory, "Report");
        var options = new JsonSerializerOptions { PropertyNamingPolicy = JsonNamingPolicy.CamelCase };
        var settings = JsonSerializer.Deserialize<Settings>(File.ReadAllText(Path.Combine(here, "report.json")), options)!;
        var encoder = VideoWriter.Encoder ?? throw new InvalidOperationException("動画を作るには FFmpeg が必要です");
        Directory.CreateDirectory(output);
        using var devices = new ComputeDevices();
        var physics = devices.AcceleratorFor(DeviceRole.Physics);
        using var tracer = new RayTracer(devices.AcceleratorFor(DeviceRole.Rendering), _ => null);
        var scenes = settings.Scenes.Select(e => Simulate(e, physics, tracer, encoder, output)).ToList();
        var data = new
        {
            made = DateTime.UtcNow.ToString("yyyy-MM-dd HH:mm 'UTC'", CultureInfo.InvariantCulture),
            commit = Git("log -1 --format=%h"),
            device = $"{physics.Name}（{physics.AcceleratorType}）",
            gpu = physics.AcceleratorType != ILGPU.Runtime.AcceleratorType.CPU,
            scenes,
            theory = Theories(physics),
            theoryNote = settings.TheoryNote,
        };
        var page = File.ReadAllText(Path.Combine(here, "report.html"));
        var path = Path.Combine(output, "index.html");
        File.WriteAllText(path, page.Replace("/*DATA*/null", JsonSerializer.Serialize(data, options)));
        Console.WriteLine($"{path}（{new FileInfo(path).Length / 1024} KB）");
    }

    private static object Simulate(Entry entry, ILGPU.Runtime.Accelerator physics, RayTracer tracer, string encoder, string output)
    {
        var clock = Stopwatch.StartNew();
        var scene = SceneSerializer.Load(Path.Combine("scenes", entry.Scene), out _);
        var session = new SimulationSession(scene, s => new SceneWorld(s, physics, _ => null));
        if (session.Play() is { } error)
            throw new InvalidOperationException($"{entry.Scene}: {error.Message.Ja}");
        session.Operate(new(entry.Drive, 0, 0));
        var checks = scene.Checks;
        var series = checks.Select(_ => new List<double?[]>()).ToList();
        // 落ちる向きを確かめる物は、通った道も描く。
        var paths = checks.Where(c => c.Quantity == "slant").Select(c => (Check: c, Points: new List<double[]>())).ToList();
        var files = entry.Shots.Select((_, i) => Path.Combine(output, $"{Path.GetFileName(entry.Scene).Split('.')[0]}-{i}.mp4")).ToArray();
        var writers = entry.Shots.Select((_, i) => new VideoWriter(files[i], Width, Height, Fps, encoder)).ToArray();
        var frames = new int[entry.Shots.Length];
        var (sample, next) = (entry.Duration / 240, 0.0);
        var end = Math.Max(entry.Duration, entry.Shots.Max(s => s.From + s.Seconds));
        while (session.Time < end)
        {
            session.Tick();
            if (session.Halt is { } halt)
                throw new InvalidOperationException($"{entry.Scene}: {halt.Ja}");
            var time = session.Time;
            if (time >= next && time <= entry.Duration + session.TimeStep)
            {
                next += sample;
                for (var i = 0; i < checks.Length; i++)
                    series[i].Add([Math.Round(time, 4), Round(session.CheckPoints[i].Computed), Round(session.CheckPoints[i].Expected)]);
                foreach (var (check, points) in paths)
                    if (session.Look() is { } look && look.Poses.TryGetValue(check.Target, out var pose))
                        points.Add([Math.Round(pose.Position.X, 4), Math.Round(pose.Position.Z, 4)]);
            }
            for (var k = 0; k < entry.Shots.Length; k++)
            {
                var shot = entry.Shots[k];
                while (frames[k] < Math.Round(shot.Seconds / shot.Speed * Fps) && time >= shot.From + frames[k] * shot.Speed / Fps)
                {
                    writers[k].Write(Draw(tracer, scene, session.Look()!, shot).Rgba);
                    frames[k]++;
                }
            }
        }
        foreach (var writer in writers)
        {
            writer.Finish();
            writer.Dispose();
        }
        var results = checks.Select((c, i) =>
        {
            var quantity = Checks.Quantities.First(q => q.Key == c.Quantity);
            var last = series[i].LastOrDefault(p => p[1] is not null && p[2] is not null);
            Console.WriteLine($"{c.Name}: {last?[1]} / {last?[2]} {quantity.Unit}");
            return new
            {
                c.Name,
                quantity = c.Quantity,
                quantity.Unit,
                basis = c.Basis.ToString(),
                c.Source,
                c.From,
                computed = last?[1],
                expected = last?[2],
                note = entry.Notes.GetValueOrDefault(c.Name) ?? entry.Note,
                series = series[i],
            };
        }).ToList();
        Console.WriteLine($"{entry.Scene}: {clock.Elapsed.TotalSeconds:F0} 秒");
        return new
        {
            entry.Title,
            entry.About,
            checks = results,
            paths = paths.Select(p => new { p.Check.Name, degrees = p.Check.Value, from = p.Check.From, p.Points }),
            videos = entry.Shots.Select((s, i) => new { s.Title, s.Speed, data = Convert.ToBase64String(File.ReadAllBytes(files[i])) }),
            seconds = Math.Round(clock.Elapsed.TotalSeconds),
        };
    }

    private static Image Draw(RayTracer tracer, Scene scene, WorldView world, Shot shot)
    {
        var placed = world.Place(scene);
        var camera = Camera.Of(placed);
        if (shot.Follow is not null || shot.Distance is not null)
        {
            var view = scene.View.FreeCamera;
            if (shot.Follow is { } name)
                view = view with { Target = placed.WorldPose(scene.Nodes.Values.Single(n => n.Name == name).Id).Position };
            camera = Camera.Of(view with { Distance = shot.Distance ?? view.Distance, Azimuth = shot.Azimuth ?? view.Azimuth, Elevation = shot.Elevation ?? view.Elevation });
        }
        return tracer.Render(placed, camera, Width, Height, surfaces: world.Surfaces, heat: world.Heat, smooth: true);
    }

    /// <summary>シーンにしない、答えのわかる問題。試験と同じ計算を、今の版で行う。</summary>
    private static List<object> Theories(ILGPU.Runtime.Accelerator physics)
    {
        WaterSolver<float, Fp32> Single(FluidGrid grid, FluidMaterial material, Func<Vector3D, double> fill, Func<Vector3D, Vector3D> velocity, Vector3D acceleration) =>
            new(physics, grid, material, fill, velocity, acceleration);
        WaterSolver<float, Fp32> Together(FluidGrid grid, FluidMaterial material, Func<Vector3D, double> fill, Func<Vector3D, Vector3D> velocity, Vector3D acceleration, IWaterBodies bodies) =>
            new(physics, grid, material, fill, velocity, acceleration, bodies);
        var rows = new List<object>();
        void Add(string name, string about, double computed, double theory)
        {
            rows.Add(new { name, about, computed, theory });
            Console.WriteLine($"{name}: {computed:G5} / {theory:G5}");
        }
        var (period, amplitude) = WaterScenarios.Sloshing(Single, 8);
        Add("水の揺れの周期（理論との比）", "左右に揺れる水。重力の波の理論の周期と比べる。格子は1mに8", period, 1);
        Add("水の揺れの大きさ（3周期後 ÷ 初め）", "粘りの無い水は揺れが減らないのが正しい。減った分は計算の誤差", amplitude, 1);
        foreach (var height in new[] { 0.25, 0.5 })
        {
            var (remaining, theory) = WaterScenarios.FlatImpact(Single, 64, 0.25, height);
            Add($"水の塊が床に当たった後の運動エネルギー（高さ {height} m）", "幅 0.25 m の水の塊。圧力の力積の理論で残る割合と比べる。格子は1mに64", remaining, theory);
        }
        Add("粘い流体の中を沈む球の速さ（理論との比）", "球が並ぶ列の厳密な級数と比べる", WaterScenarios.SettlingSphere(Together, 26, 0.12), 1);
        foreach (var density in new[] { 500, 2000, 7800 })
            Add($"水中で放した球の加速度（理論との比、密度 {density}）", "浮力と、一緒に動く水の重さから決まる値と比べる", WaterScenarios.Release(Together, 32, density), 1);
        return rows;
    }

    private static double? Round(double? value) => value is { } v && double.IsFinite(v) ? Math.Round(v, 5) : null;

    private static string Git(string arguments)
    {
        try
        {
            using var git = Process.Start(new ProcessStartInfo("git", arguments) { RedirectStandardOutput = true })!;
            return git.StandardOutput.ReadToEnd().Trim();
        }
        catch (System.ComponentModel.Win32Exception)
        {
            return "";
        }
    }
}
