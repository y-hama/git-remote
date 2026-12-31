// 描画1枚の時間を、版を交互に動かして比べる。使い方は scripts/compare.bat。
//   drive: 版ごとに worktree を作ってビルドし、シーン × 版を順番を入れ替えながら繰り返し測って、表を書く。
//   one:   1つの版で1つのシーンの状態を作り、描画を何枚か測って、1行の結果を出す。
using System.Diagnostics;
using System.Globalization;
using System.Security.Cryptography;
using System.Text;
using UniPhys.Backend;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Rendering;

CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
if (args[0] == "one")
    One(args[1], bool.Parse(args[2]));
else
    Drive(args[1], args.Contains("--cpu"));

static void One(string file, bool cpu)
{
    var scene = SceneSerializer.Load(file, out _);
    var meshes = new MeshStore();
    meshes.LoadAll(scene);
    using var devices = new ComputeDevices(cpu);
    if (!cpu)
        new DeviceSettings(DeviceSettings.DefaultPath, Microsoft.Extensions.Logging.Abstractions.NullLogger<DeviceSettings>.Instance).Apply(devices);
    // 版が違っても同じ状態を描くように、時間ではなく決まった歩数だけ進める。
    using var world = Worlds.Create(scene, devices.AcceleratorFor(DeviceRole.Physics), meshes);
    for (var i = 0; i < 3 && world.Halt is null; i++)
        world.Step();
    var view = world.Look();
    var placed = view.Place(scene);
    using var tracer = new RayTracer(devices.AcceleratorFor(DeviceRole.Rendering), meshes.Find);
    Image Draw() => tracer.Render(placed, Camera.Of(placed), 1280, 720, surfaces: view.Surfaces, heat: view.Heat);
    var image = Draw();
    Draw();
    var times = new List<double>();
    var whole = Stopwatch.StartNew();
    while (times.Count < 15 && (times.Count < 3 || whole.Elapsed.TotalSeconds < 1.5))
    {
        var clock = Stopwatch.StartNew();
        Draw();
        times.Add(clock.Elapsed.TotalMilliseconds);
    }
    times.Sort();
    Console.WriteLine($"RESULT {times[times.Count / 2]:F2} {times[0]:F2} {times[^1]:F2} {Convert.ToHexString(SHA256.HashData(image.Rgba))[..12]} {devices.DeviceFor(DeviceRole.Rendering).Name}");
}

static void Drive(string root, bool cpu)
{
    var clock = Stopwatch.StartNew();
    const double Limit = 8.5 * 60;
    (string Key, string Commit, string Note)[] versions =
    [
        ("A", "f6203832", "今朝の版"),
        ("B", "9d2bfe2a", "今朝 + 水の直し（描画の直しの前）"),
        ("C", "59339f6f", "今の版（描画の直し入り）"),
        ("D", "f0e83a1c", "今の版から、物体の組を飛ばす仕組みを外したもの"),
    ];
    string[] scenes = ["mb-time-water", "mb-water-soft", "m2-auto", "m2-fracture", "m2-blocks", "m2-mannequin", "mb-fleeing-light"];
    var repository = Run("git", root, "rev-parse", "--show-toplevel").Trim();
    var work = Path.Combine(Path.GetTempPath(), "uniphys-compare");
    var output = Path.Combine(Path.GetDirectoryName(DeviceSettings.DefaultPath), "compare");
    Directory.CreateDirectory(work);
    Directory.CreateDirectory(output);
    var report = Path.Combine(output, $"{DateTime.Now:yyyy-MM-dd_HH-mm-ss}.txt");
    var log = new StringBuilder();
    void Write(string line)
    {
        Console.WriteLine(line);
        log.AppendLine(line);
        File.WriteAllText(report, log.ToString(), new UTF8Encoding(true));
    }

    var programs = new Dictionary<string, string>();
    foreach (var v in versions)
    {
        Console.WriteLine($"版 {v.Key}（{v.Commit}）をビルドします…");
        var tree = Path.Combine(work, "tree-" + v.Commit);
        if (!Directory.Exists(Path.Combine(tree, "Solution")))
        {
            Run("git", repository, "worktree", "prune");
            Run("git", repository, "worktree", "add", "--force", "--detach", tree, v.Commit);
        }
        var project = Path.Combine(work, "project-" + v.Commit);
        Directory.CreateDirectory(project);
        foreach (var name in new[] { "compare.csproj", "Program.cs" })
            File.Copy(Path.Combine(root, "scripts", "compare", name), Path.Combine(project, name), true);
        var built = Path.Combine(project, "out");
        Run("dotnet", project, "build", "compare.csproj", "-c", "Release", "-o", built, $"-p:Uni={Path.Combine(tree, "Solution", "UniPhys")}", "--nologo");
        programs[v.Key] = Path.Combine(built, "compare.dll");
    }
    Write($"描画1枚の時間の比較（1280×720）。ビルド {clock.Elapsed.TotalSeconds:F0} 秒");
    foreach (var v in versions)
        Write($"  {v.Key}: {v.Commit} {v.Note}");

    var results = new Dictionary<(string Scene, string Key), List<(double Median, string Hash)>>();
    var device = "";
    var round = 0;
    var longest = 0.0;
    // 1回りは必ず終える。次の回りは、時間が足りる時だけ始める。回りごとに版の順を逆にして、温度や順番の偏りを打ち消す。
    while (round < 5 && (round == 0 || clock.Elapsed.TotalSeconds + longest < Limit))
    {
        var start = clock.Elapsed.TotalSeconds;
        foreach (var scene in scenes)
            foreach (var v in round % 2 == 0 ? versions : versions.Reverse().ToArray())
            {
                if (round == 0 && clock.Elapsed.TotalSeconds > Limit)
                    break;
                var gpu = Gpu();
                try
                {
                    var file = Path.Combine(root, "scenes", scene + ".uniphys.json");
                    var line = Run("dotnet", root, programs[v.Key], "one", file, cpu.ToString()).Split('\n').Last(l => l.StartsWith("RESULT ")).Trim().Split(' ', 6);
                    if (!results.TryGetValue((scene, v.Key), out var list))
                        results[(scene, v.Key)] = list = [];
                    list.Add((double.Parse(line[1]), line[4]));
                    device = line[5];
                    Write($"回 {round + 1} {scene} {v.Key}: 中央 {line[1]} 最小 {line[2]} 最大 {line[3]} ms 画 {line[4]} GPU {gpu}");
                }
                catch (Exception e)
                {
                    Write($"回 {round + 1} {scene} {v.Key}: 失敗 {e.Message}");
                }
            }
        longest = clock.Elapsed.TotalSeconds - start;
        round++;
    }

    Write("");
    Write($"まとめ（描画のデバイス: {device}、{round} 回り）。値は各回の中央値の中央値 ms。% は A との差、ばらつきは回ごとの（最大−最小）÷中央値。");
    Write("シーン | " + string.Join(" | ", versions.Select(v => v.Key)) + " | 画が A と同じか");
    foreach (var scene in scenes)
    {
        double? basis = null;
        var cells = versions.Select(v =>
        {
            if (!results.TryGetValue((scene, v.Key), out var list))
                return "—";
            var sorted = list.Select(r => r.Median).Order().ToArray();
            var middle = (sorted[(sorted.Length - 1) / 2] + sorted[sorted.Length / 2]) / 2;
            basis ??= v.Key == "A" ? middle : null;
            var spread = sorted.Length > 1 ? $"±{(sorted[^1] - sorted[0]) / middle:P0}" : "1回";
            return $"{middle:F1}（{(basis is { } b ? (middle / b - 1).ToString("+0%;-0%;0%") : "?")}、{spread}）";
        }).ToList();
        var hashes = versions.SelectMany(v => results.TryGetValue((scene, v.Key), out var l) ? l.Select(r => r.Hash) : []).Distinct().Count();
        Write($"{scene} | {string.Join(" | ", cells)} | {(hashes == 1 ? "同じ" : $"{hashes} 通り")}");
    }
    Write($"かかった時間 {clock.Elapsed.TotalSeconds:F0} 秒");
    // 比べるために作った作業場所は、利用者のリポジトリに残さない。
    foreach (var v in versions)
        try
        {
            Run("git", repository, "worktree", "remove", "--force", Path.Combine(work, "tree-" + v.Commit));
        }
        catch (Exception)
        {
        }
    Console.WriteLine($"\n結果のファイル: {report}");
}

static string Gpu()
{
    try
    {
        return Run("nvidia-smi", ".", "--query-gpu=temperature.gpu,clocks.sm", "--format=csv,noheader").Trim();
    }
    catch (Exception)
    {
        return "不明";
    }
}

static string Run(string program, string folder, params string[] arguments)
{
    var start = new ProcessStartInfo(program) { WorkingDirectory = folder, RedirectStandardOutput = true, RedirectStandardError = true, StandardOutputEncoding = Encoding.UTF8 };
    foreach (var a in arguments)
        start.ArgumentList.Add(a);
    using var process = Process.Start(start);
    var error = process.StandardError.ReadToEndAsync();
    var text = process.StandardOutput.ReadToEnd();
    if (!process.WaitForExit(TimeSpan.FromMinutes(3)))
        process.Kill(true);
    process.WaitForExit();
    return process.ExitCode == 0 ? text : throw new InvalidOperationException($"{program} {string.Join(' ', arguments)} が失敗しました: {(text + error.Result).Trim()}");
}
