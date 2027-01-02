using System.Collections.Immutable;
using System.Diagnostics;
using System.Globalization;
using System.Text;
using System.Text.Json;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Rendering;

namespace UniPhys.Backend;

/// <summary>
/// 物差し: 場面ごとの、誤差と計算量を、CPU で測る。どの場面にも同じ方法を使う。
/// 誤差は、確かめ（理論、実測、上限）を持つ場面はそれと比べ、ほかは格子（格子が無ければ時間の刻み）を細かくした計算と比べる。
/// 計算量は <see cref="WorkMeter"/> で数える。
/// </summary>
/// <remarks>`--yardstick=all`（か場面の名前の一部）と `--out=フォルダ` で起動する。途中で止めても、測り終えた場面は残り、次は続きから測る。</remarks>
internal static class Yardstick
{
    /// <summary>誤差を比べる再生の時間 [s]（シミュレーションの時間は、時間倍率を掛けた値）と、確かめにかける実際の時間の上限 [s]。</summary>
    private const double CheckTime = 3, CheckWall = 120;
    /// <summary>いちばん細かい計算にかける実際の時間 [s]。</summary>
    private const double Budget = 30;
    private static readonly TimeSpan Limit = TimeSpan.FromMinutes(25);
    /// <summary>必要な帯域を比べる相手 [byte/s]。Project.md §2.5 の性能の基準の GPU。</summary>
    private const double ReferenceBandwidth = 448e9;

    public sealed record Level(int Detail, double Reached, double TimeStep, long Cells, double? Position, double? Motion, double? Energy,
        double Updates, double Bytes, double Mass, double Momentum, double EnergyLoss, string? Failure)
    {
        /// <summary>更新の多い処理と、その割合。</summary>
        public string Most { get; init; } = "";
    }

    /// <param name="Computed">比べた終わりの時刻の、計算の値。</param>
    /// <param name="Expected">同じ時刻の、基準の値。</param>
    public sealed record Compared(string Name, CheckBasis Basis, double Error, double Computed, double Expected);

    public sealed record Found(string Name, double TimeScale)
    {
        public double? CheckError { get; init; }
        public string? CheckWorst { get; init; }
        public double CheckReached { get; init; }
        /// <summary>確かめごとの差。基準の種類は、厳密、理論、実測、上限。</summary>
        public List<Compared> Compared { get; init; } = [];
        /// <summary>時間内に値が出ず、比べられなかった確かめ。</summary>
        public List<string> NotCompared { get; init; } = [];
        public List<Level> Levels { get; init; } = [];
        public string? Failure { get; init; }
        public bool Grid { get; init; }
        public string? Note { get; init; }
    }

    private static readonly JsonSerializerOptions Json = new() { NumberHandling = System.Text.Json.Serialization.JsonNumberHandling.AllowNamedFloatingPointLiterals };

    public static int Run(string folder, string output, string only)
    {
        Console.OutputEncoding = Encoding.UTF8;
        Directory.CreateDirectory(output);
        var files = Measurement.Files(folder, only, false);
        for (var i = 0; i < files.Count; i++)
        {
            var name = Path.GetFileName(files[i]).Replace(".uniphys.json", "");
            var one = Path.Combine(output, name + ".json");
            if (File.Exists(one))
                continue;
            Console.Write($"[{i + 1}/{files.Count}] {name} ... ");
            var clock = Stopwatch.StartNew();
            var start = new ProcessStartInfo(Environment.ProcessPath!);
            if (Path.GetFileNameWithoutExtension(Environment.ProcessPath!) == "dotnet")
                start.ArgumentList.Add(typeof(Yardstick).Assembly.Location);
            foreach (var argument in new[] { $"--yardstick-one={Path.GetFullPath(files[i])}", $"--out={Path.GetFullPath(one)}", "--cpu=true", $"--folder={Path.GetFullPath(folder)}", $"--contentRoot={AppContext.BaseDirectory}" })
                start.ArgumentList.Add(argument);
            using var process = Process.Start(start)!;
            if (!process.WaitForExit(Limit))
            {
                process.Kill(true);
                process.WaitForExit();
            }
            // 打ち切っても、途中まで書いた結果は残る。
            if (!File.Exists(one))
                File.WriteAllText(one, JsonSerializer.Serialize(new Found(name, 1) { Failure = "打ち切りか異常終了で、結果が無い" }, Json));
            Console.WriteLine($"{clock.Elapsed.TotalSeconds:F0} s");
        }
        File.WriteAllText(Path.Combine(output, "yardstick.md"), Table(Directory.GetFiles(output, "*.json").Order(StringComparer.Ordinal)
            .Select(f => JsonSerializer.Deserialize<Found>(File.ReadAllText(f), Json)!).ToList()), new UTF8Encoding(true));
        return 0;
    }

    public static void RunOne(string file, string output, ComputeDevices devices, MeshStore meshes)
    {
        var name = Path.GetFileName(file).Replace(".uniphys.json", "");
        var found = new Found(name, 1);
        void Keep() => File.WriteAllText(output, JsonSerializer.Serialize(found, Json));
        try
        {
            var scene = SceneSerializer.Load(file, out _);
            meshes.LoadAll(scene);
            found = found with { TimeScale = scene.TimeScale };
            var accelerator = devices.AcceleratorFor(DeviceRole.Physics);
            var standard = WorldDetail.For(accelerator);
            IWorld Make(int level) => Worlds.Create(scene with { Detail = level }, accelerator, meshes,
                standard.At(level) with { TimeRefine = Math.Pow(2, Math.Max(0, level - scene.Detail)) });

            bool grid;
            using (var world = Make(scene.Detail))
            {
                world.Step();
                grid = world.Grids.Count > 0;
            }
            found = found with { Grid = grid };

            var finest = Math.Min(scene.Detail + 1, Detail.Finest);
            // 格子を使う場面は、粗い段階も測って、誤差と計算量の関係を出す。粗い段階は安いので、どの場面も同じに扱う。
            // 格子の無い場面は、刻みを半分にした計算と比べる。
            var coarsest = grid ? Detail.Coarsest : scene.Detail;
            var meter = WorkMeter.Start();
            // 段階ごとの内訳は、1つ前の段階までの分を引いて出す。
            var earlier = new Dictionary<string, double>();
            foreach (var m in DetailStudy.Run(Make, accelerator.Synchronize, grid ? finest : scene.Detail + 1, Budget,
                counted: () => (meter.Updates, meter.Bytes), always: !grid, until: CheckTime * scene.TimeScale))
            {
                found.Levels.Add(new(m.Level, m.Reached, m.TimeStep, m.Grids.Sum(g => g.Cells), m.Difference?.Position, m.Difference?.Motion, m.Difference?.Energy,
                    m.Updates, m.Bytes, m.MassError, m.MomentumError, m.EnergyError, m.Failure?.Ja) { Most = Shares(meter, earlier) });
                Keep();
                if (m.Level <= coarsest)
                    break;
            }
            meter.Dispose();
            // 学んだ動きで体を動かす場面は、この物差しでは体を動かさないので、確かめの値に意味が無い。
            if (scene.InTreeOrder().Any(n => n.Skill is not null))
                found = found with { Note = "学んだ動きで体を動かす場面で、この物差しは体を動かさない。確かめは比べない" };
            else if (!scene.Checks.IsEmpty)
                Checked(scene, Make, accelerator, meshes, ref found);
        }
        catch (Exception e) when (e is not OutOfMemoryException)
        {
            found = found with { Failure = (e as WorldException)?.Error.Message.Ja ?? e.Message };
        }
        Keep();
    }

    private static string Shares(WorkMeter meter, Dictionary<string, double> earlier)
    {
        var now = meter.Largest.Select(p => (p.Name, Updates: p.Updates - earlier.GetValueOrDefault(p.Name))).OrderByDescending(p => p.Updates).ToList();
        foreach (var p in meter.Largest)
            earlier[p.Name] = p.Updates;
        var total = now.Sum(p => p.Updates);
        return total > 0 ? string.Join("、", now.Take(3).Select(p => $"{p.Name} {(100 * p.Updates / total).ToString("F0", CultureInfo.InvariantCulture)}%")) : "";
    }

    /// <summary>確かめごとに、基準との差の二乗平均 ÷ 基準の二乗平均（の平方根）を求め、最も大きいものを残す。</summary>
    private static void Checked(Scene scene, Func<int, IWorld> make, ILGPU.Runtime.Accelerator accelerator, MeshStore meshes, ref Found found)
    {
        using var light = new LightMeter(accelerator, path => meshes.Find(path));
        var runner = new CheckRunner(scene, light.Measure);
        using var world = make(scene.Detail);
        var sums = new (double Difference, double Expected, int Count)[scene.Checks.Length];
        var last = new (double Computed, double Expected)[scene.Checks.Length];
        var clock = Stopwatch.StartNew();
        var time = 0.0;
        // 確かめの使う区間（始め、平均の時間、終わり）が入るまで進める。値がまだ出ない確かめがあれば、時間の上限まで続ける。
        var until = scene.Checks.Max(c => c.Until > 0 ? c.Until : c.From + c.Window + CheckTime * scene.TimeScale);
        for (var step = 0; ; step++)
        {
            runner.Add(time, world.Look());
            for (var i = 0; i < sums.Length; i++)
                if (runner.Points[i] is { Computed: { } c, Expected: { } e })
                {
                    var d = scene.Checks[i].Basis == CheckBasis.Bound ? Math.Max(0, c - e) : c - e;
                    last[i] = (c, e);
                    sums[i] = (sums[i].Difference + d * d, sums[i].Expected + e * e, sums[i].Count + 1);
                }
            if ((time >= until && sums.All(s => s.Count > 0)) || world.Halt is not null || (step > 2 && clock.Elapsed.TotalSeconds > CheckWall))
                break;
            world.Step();
            time += world.TimeStep;
        }
        found = found with
        {
            CheckReached = time,
            Compared = [.. Enumerable.Range(0, sums.Length).Where(i => sums[i].Count > 0 && sums[i].Expected > 0)
                .Select(i => new Compared(scene.Checks[i].Name, scene.Checks[i].Basis, Math.Sqrt(sums[i].Difference / sums[i].Expected), last[i].Computed, last[i].Expected))],
            NotCompared = [.. Enumerable.Range(0, sums.Length).Where(i => sums[i].Count == 0).Select(i => scene.Checks[i].Name)],
        };
    }

    /// <summary>現実（法則から厳密、理論、実測）との差の最も大きい確かめ。上限の確かめは、超えていないことしか示さないので数えない。</summary>
    private static Compared? Truth(Found f) => f.Compared.Where(c => c.Basis != CheckBasis.Bound).MaxBy(c => c.Error);

    /// <summary>細かくした計算との差。真の値との差ではない。求められなければ、理由だけ返す。</summary>
    private static (double? Difference, string Note) Convergence(Found f)
    {
        var standard = f.Levels.Count > 1 ? f.Levels[1] : null;
        if (standard is null || standard.Failure is not null)
            return (null, f.Failure ?? standard?.Failure ?? f.Levels.FirstOrDefault()?.Failure ?? "比べる細かい計算が無い");
        // 刻みも格子も変わらなければ、同じ計算どうしの比べになり、差が 0 でも収束は示せない。
        if (f.Levels[0].Cells == standard.Cells && f.Levels[0].TimeStep > standard.TimeStep * (1 - 1e-9))
            return (null, "刻みも格子も細かくできない計算");
        var (position, energy) = (standard.Position is { } p && standard.Motion is > 1e-6 and var moved ? p / moved : (double?)null, standard.Energy);
        if (position is null && energy is null)
            return (null, "動きもエネルギーの変化も無い");
        return position is { } x && x >= (energy ?? 0) ? (x, "位置") : (energy, "エネルギー");
    }

    private static string Table(List<Found> all)
    {
        static string Number(double? v, string format = "G3") => v is { } x ? x.ToString(format, CultureInfo.InvariantCulture) : "-";
        static string Percent(double? v) => v is { } x ? (100 * x).ToString(x < 0.001 ? "0.0000" : x < 0.1 ? "0.00" : "0", CultureInfo.InvariantCulture) + "%" : "-";
        var text = new StringBuilder($"# 物差し: 場面ごとの誤差と計算量（{DateTime.Now.ToString("yyyy-MM-dd", CultureInfo.InvariantCulture)}、{all.Count} 場面、CPU）\n\n");
        var truth = all.Count(f => Truth(f) is not null);
        var near = all.Count(f => Convergence(f).Difference is not null);
        var neither = all.Where(f => Truth(f) is null && Convergence(f).Difference is null).Select(f => f.Name).ToList();
        var counted = all.Count(f => f.Levels.Count > 0 && Standard(f).Updates > 0);
        text.Append($"- 計算量が数えられた場面: {counted}/{all.Count}\n- **現実（厳密・理論・実測）と比べた差がある場面: {truth}/{all.Count}**。ほかの場面の、現実との差は分からない。\n")
            .Append($"- 細かくした計算との差がある場面: {near}/{all.Count}（収束の目安。現実との差ではない）\n- どちらも無い場面: {neither.Count}（{string.Join("、", neither)}）\n\n")
            .Append("更新回数と帯域は、再生の1秒ぶん（時間倍率を掛けた値）。帯域は配列の要素の大きさから見積もった目安。")
            .Append($"「帯域の倍率」は、必要な帯域 ÷ {ReferenceBandwidth / 1e9:F0} GB/s（Project.md §2.5 の基準の GPU）で、1 を超えると帯域だけで実時間に届かない。\n")
            .Append("計算量の内訳: 刻みの数 × 格子の数 × 格子1つあたりの更新の回数（繰り返し）。\n\n")
            .Append("| 場面 | 現実との差 | 比べた確かめ（種類） | 細かくした時の差 | 比べた時間 s | 刻み /s | 格子の数 | 繰り返し | 帯域 GB/s | 帯域の倍率 | 更新の多い処理 | 破れ（質量・運動量・エネルギー） | 備考 |\n|---|---|---|---|---|---|---|---|---|---|---|---|---|\n");
        foreach (var f in all)
        {
            var real = Truth(f);
            var (difference, note) = Convergence(f);
            var s = f.Levels.Count > 0 ? Standard(f) : null;
            var steps = s is { TimeStep: > 0 } ? f.TimeScale / s.TimeStep : (double?)null;
            var band = s is null ? (double?)null : s.Bytes * f.TimeScale;
            var repeats = s is { Cells: > 0, TimeStep: > 0 } ? s.Updates * s.TimeStep / s.Cells : (double?)null;
            var basis = real is null ? "-" : $"{real.Name}（{real.Basis switch { CheckBasis.Exact => "厳密", CheckBasis.Theory => "理論", CheckBasis.Measured => "実測", _ => "上限" }}）";
            text.Append($"| {f.Name} | {Percent(real?.Error)} | {basis.Replace('|', '/')} | {(difference is null ? "-" : $"{Percent(difference)}（{note}）")} | {(difference is null ? "-" : Number(s!.Reached))} | {Number(steps)} | {(s is { Cells: > 0 } ? s.Cells.ToString(CultureInfo.InvariantCulture) : "-")} | {Number(repeats)} | ")
                .Append($"{Number(band / 1e9)} | {Number(band / ReferenceBandwidth)} | {s?.Most.Replace('|', '/')} | ")
                .Append(s is null ? "-" : $"{Percent(s.Mass)}・{Percent(s.Momentum)}・{Percent(s.EnergyLoss)}")
                .Append($" | {(f.Note ?? f.Failure ?? s?.Failure ?? (difference is null ? note : "")).Replace('|', '/')} |\n");
        }
        var missed = all.Where(f => f.NotCompared.Count > 0).ToList();
        if (missed.Count > 0)
            text.Append($"\n時間内に値が出ず、比べられなかった確かめ: {string.Join("、", missed.Select(f => $"{f.Name}（{string.Join("・", f.NotCompared)}）"))}\n");
        text.Append("\n## 確かめごとの差\n\n| 場面 | 確かめ | 種類 | 差（区間の二乗平均） | 終わりの計算の値 | 終わりの基準の値 | 比べた時間 s |\n|---|---|---|---|---|---|---|\n");
        foreach (var f in all)
            foreach (var c in f.Compared.Where(c => c.Basis != CheckBasis.Bound))
                text.Append($"| {f.Name} | {c.Name.Replace('|', '/')} | {c.Basis} | {Percent(c.Error)} | {Number(c.Computed, "G4")} | {Number(c.Expected, "G4")} | {Number(f.CheckReached)} |\n");
        text.Append("\n## 細かさごとの誤差と計算量\n\n| 場面 | 段階（0 が場面の標準からの差） | 格子の数 | 位置の差 m | エネルギーの差 | 更新回数 /s | 帯域 GB/s |\n|---|---|---|---|---|---|---|\n");
        foreach (var f in all.Where(f => f.Levels.Count > 2))
        {
            var standard = f.Levels[1].Detail;
            foreach (var l in f.Levels)
                text.Append($"| {f.Name} | {l.Detail - standard:+0;-0;0} | {l.Cells} | {(l == f.Levels[0] ? "基準" : Number(l.Position))} | {(l == f.Levels[0] ? "基準" : Percent(l.Energy))} | {Number(l.Updates * f.TimeScale)} | {Number(l.Bytes * f.TimeScale / 1e9)} |\n");
        }
        return text.ToString();

        static Level Standard(Found f) => f.Levels.Count > 1 ? f.Levels[1] : f.Levels[0];
    }
}
