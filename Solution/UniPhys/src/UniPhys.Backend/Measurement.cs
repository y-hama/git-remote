using System.Diagnostics;
using System.Globalization;
using System.Text;
using System.Text.Json;
using System.Text.Json.Serialization;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Rendering;

namespace UniPhys.Backend;

/// <summary>
/// 一回の実行で、シーンの速さと、GPU の結果が CPU と合うかを測り、前の版と比べる報告を作る。
/// 省くと index.json で quick に順位を付けた代表のシーンだけを、大事な順に10分以内で測り、all ですべてのシーンを測る。
/// シーンごとに別のプロセスで測るので、1つのシーンで落ちても残りは続く。測り方はシーンによらず、シーンの名前をコードに書かない。
/// </summary>
public static class Measurement
{
    private const int Width = 320, Height = 180;
    /// <summary>GPU と CPU を比べるために進めるステップの数の上限と、進める時間の上限 [s]。</summary>
    private const int CompareSteps = 60;
    private const double CompareBudget = 30;
    /// <summary>代表だけを測る時の、比べるために進める時間の上限 [s]。</summary>
    private const double QuickCompareBudget = 5;
    /// <summary>代表だけを測る回の、始めてから終わるまでの上限。ビルドを含み、始めた時刻は環境変数で受け取る。</summary>
    public static readonly TimeSpan QuickTotal = TimeSpan.FromMinutes(10);
    /// <summary>報告を書いて開くために残す時間。</summary>
    private static readonly TimeSpan Margin = TimeSpan.FromSeconds(20);
    public const string StartVariable = "UNIPHYS_MEASURE_START";
    public const double QuickComparisonSeconds = QuickCompareBudget;
    /// <summary>すべてのシーンを測る時の指定。</summary>
    public const string Everything = "all";
    /// <summary>世界を並べて測る時の、世界の数と、測る時間 [s]。</summary>
    private const int ManyWorlds = 256;
    /// <summary>内訳に残すカーネルの数。</summary>
    private const int BreakdownKernels = 30;
    private const double ManyBudget = 2;
    private static readonly TimeSpan Limit = TimeSpan.FromMinutes(10);
    /// <summary>「違いが大きい」と印を付ける値。合格の基準ではなく、読む時の目印。</summary>
    public const double PositionMark = 1e-3, EnergyMark = 0.01, ImageMark = 1;
    /// <summary>表面の点を番号どうしで比べて、これより離れる時は、順番によらない比べ方にする [m]。</summary>
    private const double OrderMark = 1e-6;

    private static readonly JsonSerializerOptions Json = new() { NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals, WriteIndented = true };

    /// <param name="Position">物の位置と表面の点の、いちばん大きい差 [m]。</param>
    /// <param name="Energy">全エネルギーの差 ÷ CPU のエネルギーの大きさ。</param>
    /// <param name="Image">同じ状態を描いた画像の、色の差の平均（0〜255）。</param>
    public sealed record Agreement(int Steps, double? Position, double? Energy, double? Image, string? Problem);

    /// <param name="Cpu">CPU の物理の1ステップ [s]。</param>
    /// <param name="Many">世界を並べた時の、全世界で1秒に進む歩数。並べられないシーンは null。</param>
    public sealed record SceneResult(string Scene, SpeedTest.Timing? Speed = null, double? Cpu = null, double? Many = null, Agreement? Agreement = null,
        string? CpuImage = null, string? GpuImage = null, List<string>? Failures = null, double? Seconds = null, List<string>? Breakdown = null);

    public sealed record Result(string Made, string Commit, string Gpu, string Processor, string Only, int Total, List<SceneResult> Scenes, bool Quick = false, List<string>? Skipped = null);

    /// <param name="started">10分を数え始める時刻。省くと、環境変数（measure.bat がビルドの前に入れる）か、今。</param>
    public static int Run(string folder, string only, string? output, bool cpuOnly, DateTimeOffset? started = null)
    {
        started ??= long.TryParse(Environment.GetEnvironmentVariable(StartVariable), out var seconds) ? DateTimeOffset.FromUnixTimeSeconds(seconds) : DateTimeOffset.UtcNow;
        Console.OutputEncoding = Encoding.UTF8;
        output = Path.GetFullPath(output ?? Path.Combine(Path.GetDirectoryName(DeviceSettings.DefaultPath)!, "measure", DateTime.Now.ToString("yyyy-MM-dd_HH-mm-ss", CultureInfo.InvariantCulture)));
        Directory.CreateDirectory(output);
        var quick = only.Length == 0;
        if (only.Equals(Everything, StringComparison.OrdinalIgnoreCase))
            only = "";
        var files = Files(folder, only, quick);
        if (files.Count == 0)
        {
            Console.WriteLine($"「{only}」を含むシーンがありません");
            return 1;
        }
        string gpu;
        using (var devices = Devices(cpuOnly))
        {
            var physics = devices.DeviceFor(DeviceRole.Physics);
            var rendering = devices.DeviceFor(DeviceRole.Rendering);
            gpu = physics.Kind == DeviceKind.Cpu && rendering.Kind == DeviceKind.Cpu ? "" : $"物理 {physics.Name}（{physics.Kind}）、描画 {rendering.Name}（{rendering.Kind}）";
        }
        var result = new Result(DateTime.Now.ToString("yyyy-MM-dd HH:mm", CultureInfo.InvariantCulture), Commit(folder), gpu,
            $"{Environment.MachineName} / {Environment.ProcessorCount} スレッド", only, files.Count, [], quick, []);
        DateTimeOffset? deadline = quick ? started.Value + QuickTotal - Margin : null;
        var earlier = Earlier(output, result);
        Console.WriteLine(gpu.Length == 0 ? "GPU が使えないので、CPU だけを測ります。" : $"GPU: {gpu}");
        Console.WriteLine($"{(quick ? $"代表の {files.Count} 個のシーンを測ります（すべて測るには {Everything} を付けます）" : $"{files.Count} 個のシーンを測ります")}。途中で閉じても、そこまでの報告は残ります。\n出力先: {output}\n");
        var clock = Stopwatch.StartNew();
        for (var i = 0; i < files.Count; i++)
        {
            var name = Path.GetFileName(files[i]).Replace(".uniphys.json", "");
            var left = deadline - DateTimeOffset.UtcNow;
            if (left < TimeSpan.FromSeconds(5))
            {
                result.Skipped!.Add(name);
                continue;
            }
            Console.Write($"[{i + 1}/{files.Count}] {name} ... ");
            var from = clock.Elapsed.TotalSeconds;
            var measured = Child(files[i], Path.Combine(output, "one.json"), cpuOnly, quick, name, left);
            measured = measured with { Seconds = clock.Elapsed.TotalSeconds - from };
            result.Scenes.Add(measured);
            Console.WriteLine(measured.Failures is { Count: > 0 } f ? $"失敗あり: {f[0]}" : "完了");
            // 1つ終わるごとに書き直すので、途中で止まっても結果が残る。
            File.WriteAllText(Path.Combine(output, "result.json"), JsonSerializer.Serialize(result, Json));
            File.WriteAllText(Path.Combine(output, "report.html"), MeasurementPage.Make(result, earlier), new UTF8Encoding(true));
        }
        // 時間切れで測らなかったシーンも、報告に残す。
        File.WriteAllText(Path.Combine(output, "result.json"), JsonSerializer.Serialize(result, Json));
        File.WriteAllText(Path.Combine(output, "report.html"), MeasurementPage.Make(result, earlier), new UTF8Encoding(true));
        File.Delete(Path.Combine(output, "one.json"));
        if (result.Skipped!.Count > 0)
            Console.WriteLine($"\n{QuickTotal.TotalMinutes:F0} 分の上限で、測れなかったシーン: {string.Join("、", result.Skipped)}");
        Console.WriteLine($"\n{clock.Elapsed.TotalMinutes:F0} 分で終わりました。報告: {Path.Combine(output, "report.html")}");
        return 0;
    }

    /// <summary>測るシーンのファイル。代表と、その大事な順は、フォルダの index.json が決める。印が1つも無ければ、すべて測る。</summary>
    public static List<string> Files(string folder, string only, bool quick)
    {
        var files = Directory.GetFiles(folder, "*.uniphys.json").Where(f => Path.GetFileName(f).Contains(only, StringComparison.OrdinalIgnoreCase)).Order(StringComparer.Ordinal).ToList();
        if (!quick)
            return files;
        var catalog = Catalog.Read(folder);
        var chosen = files.Where(f => catalog.QuickRank(Path.GetFileName(f)) > 0).OrderBy(f => catalog.QuickRank(Path.GetFileName(f))).ToList();
        return chosen.Count > 0 ? chosen : files;
    }

    /// <summary>同じ PC と同じ GPU で、前に測った結果を古い順に返す。</summary>
    private static List<Result> Earlier(string output, Result now)
    {
        var found = new List<Result>();
        foreach (var folder in Directory.GetDirectories(Path.GetDirectoryName(output)!).Order(StringComparer.Ordinal))
        {
            var file = Path.Combine(folder, "result.json");
            if (folder == output || !File.Exists(file))
                continue;
            try
            {
                if (JsonSerializer.Deserialize<Result>(File.ReadAllText(file), Json) is { Scenes: not null } r && r.Gpu == now.Gpu && r.Processor == now.Processor)
                    found.Add(r);
            }
            catch (JsonException)
            {
                // 途中で切れた古い結果は使わない。
            }
        }
        return found;
    }

    private static SceneResult Child(string scene, string output, bool cpuOnly, bool quick, string name, TimeSpan? left)
    {
        File.Delete(output);
        var start = new ProcessStartInfo(Environment.ProcessPath!);
        // dotnet から dll を起動した時は、dll の場所も渡す。
        if (Path.GetFileNameWithoutExtension(Environment.ProcessPath!) == "dotnet")
            start.ArgumentList.Add(typeof(Measurement).Assembly.Location);
        foreach (var argument in new[] { $"--measure-one={Path.GetFullPath(scene)}", $"--out={output}", $"--cpu={cpuOnly}", $"--quick={quick}", $"--folder={Path.GetDirectoryName(Path.GetFullPath(scene))}", $"--contentRoot={AppContext.BaseDirectory}" })
            start.ArgumentList.Add(argument);
        // 短い回は数歩しか進めないので、.NET が計算をすぐ最適化し直すようにする。そうしないと、CPU の時間が数倍に出る。
        start.Environment["DOTNET_TC_CallCountingDelayMs"] = "0";
        using var process = Process.Start(start)!;
        string? ended = null;
        var cut = left < Limit;
        if (!process.WaitForExit(cut ? left!.Value : Limit))
        {
            process.Kill(true);
            process.WaitForExit();
            ended = cut ? $"全体の {QuickTotal.TotalMinutes:F0} 分の上限で打ち切りました" : $"{Limit.TotalMinutes:F0} 分で終わらないので打ち切りました";
        }
        else if (process.ExitCode != 0)
            ended = $"測定のプロセスが異常終了しました（終了コード {process.ExitCode}）";
        SceneResult? read = null;
        try
        {
            if (File.Exists(output))
                read = JsonSerializer.Deserialize<SceneResult>(File.ReadAllText(output), Json);
        }
        catch (JsonException)
        {
            // 打ち切った時に、書いている途中だった。
        }
        var measured = read ?? new SceneResult(name);
        return ended is null ? measured : measured with { Failures = [.. measured.Failures ?? [], ended] };
    }

    private static ComputeDevices Devices(bool cpuOnly)
    {
        var devices = new ComputeDevices(cpuOnly);
        if (!cpuOnly)
            new DeviceSettings(DeviceSettings.DefaultPath, Microsoft.Extensions.Logging.Abstractions.NullLogger<DeviceSettings>.Instance).Apply(devices);
        return devices;
    }

    /// <summary>1つのシーンを測って、JSON に書く。段階ごとに書き足し、途中で落ちてもそこまでを残す。</summary>
    public static void RunOne(string file, string output, bool cpuOnly, bool quick = false)
    {
        var result = new SceneResult(Path.GetFileName(file).Replace(".uniphys.json", ""), Failures: []);
        void Save() => File.WriteAllText(output, JsonSerializer.Serialize(result, Json));
        void Try(string stage, Action action)
        {
            // 先に段階の名前を書いておくと、プロセスごと落ちた時にどこかがわかる。
            result.Failures!.Add($"{stage}の途中で止まりました");
            Save();
            var at = result.Failures.Count - 1;
            try
            {
                action();
                result.Failures.RemoveAt(at);
            }
            catch (Exception e)
            {
                result.Failures[at] = $"{stage}: {e.Message.ReplaceLineEndings(" ")}";
            }
            Save();
        }
        var scene = SceneSerializer.Load(file, out _);
        var meshes = new MeshStore();
        meshes.LoadAll(scene);
        using var cpu = new ComputeDevices(true);
        using var chosen = Devices(cpuOnly);
        var gpuPhysics = chosen.DeviceFor(DeviceRole.Physics).Kind != DeviceKind.Cpu;
        var gpuDrawing = chosen.DeviceFor(DeviceRole.Rendering).Kind != DeviceKind.Cpu;

        // 標準の細かさはデバイスのメモリで変わる。比べる時は、同じ格子になるように、両方を CPU の標準にする。
        var common = WorldDetail.For(cpu.AcceleratorFor(DeviceRole.Physics)).At(scene.Detail);
        WorldView? reference = null;
        var steps = 0;
        // CPU と GPU を1歩ずつ交互に進める。GPU が遅くても、時間の上限で打ち切る所が両方で同じ歩数になる。
        Try(gpuPhysics ? "GPU と CPU の計算の比較" : "CPU の計算", () =>
        {
            using var world = Worlds.Create(scene, cpu.AcceleratorFor(DeviceRole.Physics), meshes, common);
            using var other = gpuPhysics ? Worlds.Create(scene, chosen.AcceleratorFor(DeviceRole.Physics), meshes, common) : null;
            var clock = Stopwatch.StartNew();
            var spent = new Stopwatch();
            var first = TimeSpan.Zero;
            for (; steps < CompareSteps && world.Halt is null && (steps < 2 || clock.Elapsed.TotalSeconds < (quick ? QuickCompareBudget : CompareBudget)); steps++)
            {
                spent.Start();
                world.Step();
                spent.Stop();
                if (steps == 0)
                    first = spent.Elapsed;
                if (other is { Halt: null })
                    other.Step();
            }
            reference = world.Look();
            // 初めの1歩は、計算のプログラムの準備を含むので数えない。
            result = result with { Cpu = steps > 1 ? (spent.Elapsed - first).TotalSeconds / (steps - 1) : null };
            if (other is not null)
                result = result with { Agreement = Compare(steps, reference, other.Look()) };
        });
        // index.json の印があるシーンは、次に直す所を探せるように、カーネルごとの時間も残す。
        var rows = Catalog.Read(Path.GetDirectoryName(Path.GetFullPath(file))!).HasBreakdown(Path.GetFileName(file)) ? new List<string>() : null;
        Try("速さの測定", () => result = result with { Speed = SpeedTest.Time(chosen, scene, meshes, result.Scene, rows, BreakdownKernels), Breakdown = rows });
        if (reference is not null)
            Try("描画の比較", () =>
            {
                var cpuImage = Draw(cpu, scene, meshes, reference);
                result = result with { CpuImage = Png(cpuImage, output) };
                if (!gpuDrawing)
                    return;
                var gpuImage = Draw(chosen, scene, meshes, reference);
                var difference = cpuImage.Rgba.Zip(gpuImage.Rgba).Sum(p => (double)Math.Abs(p.First - p.Second)) / (3.0 * Width * Height);
                result = result with
                {
                    GpuImage = Png(gpuImage, output),
                    Agreement = (result.Agreement ?? new(steps, null, null, null, null)) with { Image = difference },
                };
            });
        Try("世界を並べた速さ", () => result = result with { Many = Many(scene, chosen, meshes) });
    }

    private static Image Draw(ComputeDevices devices, Scene scene, MeshStore meshes, WorldView view)
    {
        using var tracer = new RayTracer(devices.AcceleratorFor(DeviceRole.Rendering), meshes.Find);
        var placed = view.Place(scene);
        return tracer.Render(placed, Camera.Of(placed), Width, Height, surfaces: view.Surfaces, heat: view.Heat);
    }

    private static string Png(Image image, string beside)
    {
        var path = beside + ".png";
        ImageEncoder.Save(image, path);
        var data = Convert.ToBase64String(File.ReadAllBytes(path));
        File.Delete(path);
        return data;
    }

    /// <summary>同じ数だけ進めた2つの状態の差。非数があれば、差ではなく問題として返す。</summary>
    public static Agreement Compare(int steps, WorldView expected, WorldView actual)
    {
        var position = 0.0;
        string? problem = null;
        void Point(Vector3D a, Vector3D b)
        {
            var d = (a - b).Length;
            if (!double.IsFinite(d))
                problem = "位置が数でなくなりました";
            else
                position = Math.Max(position, d);
        }
        if (expected.Poses.Count != actual.Poses.Count || expected.Surfaces.Count != actual.Surfaces.Count)
            problem = expected.Poses.Count != actual.Poses.Count ? $"物の数が違います（CPU {expected.Poses.Count}、GPU {actual.Poses.Count}）" : $"変形した物の数が違います（CPU {expected.Surfaces.Count}、GPU {actual.Surfaces.Count}）";
        foreach (var (id, pose) in expected.Poses)
            if (actual.Poses.TryGetValue(id, out var other))
                Point(pose.Position, other.Position);
        foreach (var (id, surface) in expected.Surfaces)
        {
            if (!actual.Surfaces.TryGetValue(id, out var other))
                continue;
            var (a, b) = (surface.Vertices, other.Vertices);
            if (a.Length == b.Length)
            {
                var far = 0.0;
                for (var i = 0; i < a.Length; i++)
                    far = Math.Max(far, (a[i] - b[i]).Length);
                // 水面の三角形は、並列に作るので、同じ形でも並ぶ順がデバイスで変わる。番号どうしで合わない時は、いちばん近い点どうしで比べる。
                if (far > OrderMark && double.IsFinite(far))
                    far = Math.Max(Farthest(a, b), Farthest(b, a));
                Point(new(far, 0, 0), default);
                if (b.Any(p => !double.IsFinite(p.Length)))
                    problem = "位置が数でなくなりました";
            }
            else if (a.Length > 0 && b.Length > 0)
            {
                // 水面のように点の数が変わる面は、占める範囲で比べる。
                Point(Bound(a, Math.Min), Bound(b, Math.Min));
                Point(Bound(a, Math.Max), Bound(b, Math.Max));
            }
            else
                problem = "片方の表面がありません";
        }
        var (e, g) = (expected.Total, actual.Total);
        var size = Math.Abs(e.KineticEnergy) + Math.Abs(e.ElasticEnergy) + Math.Abs(e.PotentialEnergy) + Math.Abs(e.Heat);
        var energy = size > 0 ? Math.Abs(g.TotalEnergy - e.TotalEnergy) / size : Math.Abs(g.TotalEnergy - e.TotalEnergy);
        if (!double.IsFinite(energy))
            problem = "エネルギーが数でなくなりました";
        return new(steps, position, double.IsFinite(energy) ? energy : null, null, problem);
    }

    /// <summary>from の各点から to のいちばん近い点までの距離の、最大 [m]。順番によらない。</summary>
    private static double Farthest(Vector3D[] from, Vector3D[] to)
    {
        var (low, high) = (Bound(to, Math.Min), Bound(to, Math.Max));
        var span = high - low;
        // 表面の点は面に並ぶので、ます目の数が点の数くらいになる幅にする。
        var width = Math.Max(Math.Max(span.X, Math.Max(span.Y, span.Z)) / Math.Sqrt(to.Length), 1e-9);
        (long, long, long) Cell(Vector3D p) => ((long)Math.Floor((p.X - low.X) / width), (long)Math.Floor((p.Y - low.Y) / width), (long)Math.Floor((p.Z - low.Z) / width));
        var cells = to.ToLookup(Cell);
        var farthest = 0.0;
        foreach (var p in from)
        {
            var (x, y, z) = Cell(p);
            var nearest = double.PositiveInfinity;
            // 近います目から順に、殻を広げて探す。殻の内側の距離より近い点が見つかれば、そこが答え。
            for (var ring = 0; ring <= 8 && nearest > (ring - 1) * width; ring++)
                for (var i = -ring; i <= ring; i++)
                    for (var j = -ring; j <= ring; j++)
                        for (var k = -ring; k <= ring; k++)
                            if (Math.Max(Math.Abs(i), Math.Max(Math.Abs(j), Math.Abs(k))) == ring)
                                foreach (var q in cells[(x + i, y + j, z + k)])
                                    nearest = Math.Min(nearest, (p - q).Length);
            // 遠く離れた点は、全部と比べる。
            if (nearest > 8 * width)
                foreach (var q in to)
                    nearest = Math.Min(nearest, (p - q).Length);
            farthest = Math.Max(farthest, nearest);
        }
        return farthest;
    }

    private static Vector3D Bound(Vector3D[] points, Func<double, double, double> pick) =>
        points.Aggregate((a, b) => new(pick(a.X, b.X), pick(a.Y, b.Y), pick(a.Z, b.Z)));

    /// <summary>世界を並べて動かした時の、全世界で1秒に進む歩数。並べて解けないシーンは null。</summary>
    private static double? Many(Scene scene, ComputeDevices devices, MeshStore meshes)
    {
        try
        {
            for (var contacts = 0; ;)
            {
                using var batch = new SceneBatch(scene, devices.AcceleratorFor(DeviceRole.Physics), path => meshes.Find(path)?.Mesh, ManyWorlds, contacts);
                batch.Step();
                batch.Wait();
                var clock = Stopwatch.StartNew();
                var steps = 0;
                do
                {
                    batch.Step();
                    batch.Wait();
                    steps++;
                }
                while (clock.Elapsed.TotalSeconds < ManyBudget);
                var seconds = clock.Elapsed.TotalSeconds;
                if (batch.Failure.HasFlag(BatchFailure.TooManyContacts))
                {
                    contacts = 2 * Math.Max(contacts, batch.ContactLimit);
                    continue;
                }
                if (batch.Failure != BatchFailure.None)
                    throw new InvalidOperationException($"計算を続けられなくなりました（{batch.Failure}）");
                return ManyWorlds * steps / seconds;
            }
        }
        catch (BatchException)
        {
            return null;
        }
    }

    private static string Commit(string folder)
    {
        static string Git(string at, string arguments)
        {
            using var git = Process.Start(new ProcessStartInfo("git", arguments) { RedirectStandardOutput = true, RedirectStandardError = true, WorkingDirectory = at })!;
            var text = git.StandardOutput.ReadToEnd().Trim();
            git.WaitForExit();
            return git.ExitCode == 0 ? text : "";
        }
        try
        {
            var commit = Git(folder, "log -1 --format=%h");
            return commit.Length > 0 && Git(folder, "status --porcelain -uno").Length > 0 ? commit + "（手元の変更あり）" : commit;
        }
        catch (System.ComponentModel.Win32Exception)
        {
            return "";
        }
    }
}
