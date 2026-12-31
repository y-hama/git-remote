using System.Diagnostics;
using System.Globalization;
using System.Text;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Rendering;

namespace UniPhys.Backend;

/// <summary>シーンを1つずつ開き、物理と描画の速さを測って、表にする。画面は使わない。</summary>
public static class SpeedTest
{
    private const int Width = 1280, Height = 720;
    /// <summary>1つのシーンの物理を測る時間 [s] と、初めの数えないステップの数。</summary>
    private const double Budget = 3;
    private const int WarmUp = 3, Drawings = 5;

    public static string DefaultPath => Path.Combine(Path.GetDirectoryName(DeviceSettings.DefaultPath)!, "speed.md");

    /// <param name="only">ファイル名に含まれる文字。空なら、フォルダのすべてのシーン。</param>
    /// <param name="write">1行できるたびに呼ぶ。</param>
    public static void Run(ComputeDevices devices, string folder, string only, Action<string> write)
    {
        write($"物理: {devices.DeviceFor(DeviceRole.Physics).Name}、描画: {devices.DeviceFor(DeviceRole.Rendering).Name}、画像: {Width}×{Height}、CPU: {Environment.ProcessorCount} スレッド");
        write("");
        write(string.Create(CultureInfo.InvariantCulture, $"何もしない計算を1回起動して終わりを待つ往復: 物理 {RoundTrip(devices.AcceleratorFor(DeviceRole.Physics)):F3} ms、描画 {RoundTrip(devices.AcceleratorFor(DeviceRole.Rendering)):F3} ms"));
        write("");
        write("「速さの割合」が 1 以上なら、シーンに決めた速さで動かせる。「描画 fps」は、描画だけを続けた時の1秒あたりの枚数。");
        write("");
        write("| シーン | 準備 s | 1ステップ ms | 時間刻み s | 速さの割合 | 描画 ms | 描画 fps |");
        write("| --- | --- | --- | --- | --- | --- | --- |");
        var breakdown = new List<string>();
        foreach (var file in Directory.GetFiles(folder, "*.uniphys.json").Order(StringComparer.Ordinal))
        {
            var name = Path.GetFileName(file).Replace(".uniphys.json", "");
            if (!name.Contains(only, StringComparison.OrdinalIgnoreCase))
                continue;
            try
            {
                write($"| {name} | {Measure(devices, SceneSerializer.Load(file, out _), name, breakdown)} |");
            }
            catch (Exception e)
            {
                // 1つのシーンの不具合で、残りの計測を止めない。
                write($"| {name} | 失敗: {e.Message.ReplaceLineEndings(" ")} | | | | | |");
            }
        }
        write("");
        write("時間の内訳。物理は1ステップ、写しは1回、描画は1枚あたり。起動するたびに終わりを待って測り直すので、合計は上の表と一致しない。「ほか」は、CPU の計算と、結果の読み戻しの時間。");
        write("");
        write("| 対象 | シーン | 合計 ms | カーネル ms | ほか ms | 起動の回数 | 時間の長いカーネル（ms、回数） |");
        write("| --- | --- | --- | --- | --- | --- | --- |");
        foreach (var line in breakdown)
            write(line);
    }

    /// <summary>処理を繰り返して、1回あたりの時間とカーネルの内訳を、表の1行にする。</summary>
    /// <param name="before">毎回、数える前に行う処理。</param>
    private static string Breakdown(string target, string scene, Action once, int most, Func<bool> more, int kernels = 4, Action? before = null)
    {
        KernelProbe? probe = before is null ? KernelProbe.Start() : null;
        var clock = new Stopwatch();
        var whole = Stopwatch.StartNew();
        var (times, seconds, launches) = (0, 0.0, 0);
        var names = new Dictionary<string, (int Launches, double Seconds)>();
        do
        {
            if (before is not null)
            {
                before();
                probe = KernelProbe.Start();
            }
            clock.Start();
            once();
            clock.Stop();
            times++;
            if (before is not null)
            {
                Count();
                probe!.Dispose();
            }
        }
        while (times < most && whole.Elapsed.TotalSeconds < (before is null ? 1 : 5) && more());
        if (before is null)
        {
            Count();
            probe!.Dispose();
        }
        void Count()
        {
            (seconds, launches) = (seconds + probe!.Seconds, launches + probe.Launches);
            foreach (var k in probe.Longest)
            {
                var (n, t) = names.GetValueOrDefault(k.Name);
                names[k.Name] = (n + k.Launches, t + k.Seconds);
            }
        }
        var (total, inside) = (clock.Elapsed.TotalMilliseconds / times, seconds * 1000 / times);
        var longest = string.Join("、", names.OrderByDescending(k => k.Value.Seconds).Take(kernels).Select(k => string.Create(CultureInfo.InvariantCulture, $"{k.Key} {k.Value.Seconds * 1000 / times:G3}（{(double)k.Value.Launches / times:0.#}）")));
        return string.Create(CultureInfo.InvariantCulture, $"| {target} | {scene} | {total:G3} | {inside:G3} | {Math.Max(0, total - inside):G3} | {(double)launches / times:0.#} | {longest} |");
    }

    /// <summary>何もしないカーネルを起動して、終わりを待つまでの時間 [ms]。</summary>
    private static double RoundTrip(Accelerator accelerator)
    {
        using var buffer = accelerator.Allocate1D<int>(1);
        var kernel = accelerator.LoadKernel<ArrayView<int>>(Nothing);
        const int times = 200;
        kernel(1, buffer.View);
        accelerator.Synchronize();
        var clock = Stopwatch.StartNew();
        for (var i = 0; i < times; i++)
        {
            kernel(1, buffer.View);
            accelerator.Synchronize();
        }
        return clock.Elapsed.TotalMilliseconds / times;
    }

    private static void Nothing(Index1D i, ArrayView<int> values) => values[i] = 0;

    private static string Measure(ComputeDevices devices, Scene scene, string name, List<string> breakdown)
    {
        var meshes = new MeshStore();
        meshes.LoadAll(scene);
        var t = Time(devices, scene, meshes, name, breakdown);
        return string.Create(CultureInfo.InvariantCulture, $"{t.Ready:F1} | {t.StepSeconds * 1000:G3} | {t.TimeStep:G3} | {t.Speed?.ToString("G3", CultureInfo.InvariantCulture) ?? "停止"} | {t.DrawSeconds * 1000:F0} | {1 / t.DrawSeconds:F1}");
    }

    /// <param name="Ready">世界を作って、初めの数ステップが終わるまでの時間 [s]。</param>
    /// <param name="Speed">シーンに決めた速さに対する割合。1ステップも進めなければ null。</param>
    public sealed record Timing(double Ready, double StepSeconds, double TimeStep, double? Speed, double DrawSeconds);

    /// <summary>1つのシーンの、物理の1ステップと描画の1枚の時間を測る。</summary>
    /// <param name="breakdown">指定すれば、カーネルの内訳の行を足す。</param>
    public static Timing Time(ComputeDevices devices, Scene scene, MeshStore meshes, string name, List<string>? breakdown = null, int kernels = 4)
    {
        var clock = Stopwatch.StartNew();
        using var world = Worlds.Create(scene, devices.AcceleratorFor(DeviceRole.Physics), meshes);
        for (var i = 0; i < WarmUp && world.Halt is null; i++)
            world.Step();
        // 状態の写しは、画面に出すたびに要る。GPU に頼んだ計算が終わるのを待つ役目も持つ。
        var view = world.Look();
        var ready = clock.Elapsed.TotalSeconds;

        clock.Restart();
        var steps = 0;
        // 表示は1秒に30枚として、その間隔ごとに写しを取る。
        for (var shown = 0.0; clock.Elapsed.TotalSeconds < Budget && world.Halt is null; steps++)
        {
            world.Step();
            if (clock.Elapsed.TotalSeconds - shown < 1.0 / 30)
                continue;
            view = world.Look();
            shown = clock.Elapsed.TotalSeconds;
        }
        view = world.Look();
        var each = clock.Elapsed.TotalSeconds / Math.Max(1, steps);
        if (world.Halt is null)
            breakdown?.Add(Breakdown("物理", name, world.Step, 100, () => world.Halt is null, kernels));
        // 画面に出すたびの写しの時間。ステップを1つ進めてから写し、写しの分だけを数える。
        if (world.Halt is null && breakdown is not null)
            breakdown.Add(Breakdown("写し", name, () => world.Look(), 20, () => world.Halt is null, kernels, () =>
            {
                world.Step();
                devices.AcceleratorFor(DeviceRole.Physics).Synchronize();
            }));

        if (world.Halt is null && breakdown is not null)
        {
            var accelerator = devices.AcceleratorFor(DeviceRole.Physics);
            foreach (var line in world.Examine().Prepend(string.Create(CultureInfo.InvariantCulture, $"何もしない計算の往復: {RoundTrip(accelerator):F3} ms")))
                breakdown.Add($"| 調査 | {name} | | | | | {line} |");
        }

        using var tracer = new RayTracer(devices.AcceleratorFor(DeviceRole.Rendering), meshes.Find);
        var placed = view.Place(scene);
        Image Draw() => tracer.Render(placed, Camera.Of(placed), Width, Height, surfaces: view.Surfaces, heat: view.Heat);
        Draw();
        clock.Restart();
        var drawn = 0;
        for (; drawn < Drawings && (drawn == 0 || clock.Elapsed.TotalSeconds < Budget); drawn++)
            Draw();
        var drawing = clock.Elapsed.TotalSeconds / drawn;
        breakdown?.Add(Breakdown("描画", name, () => Draw(), Drawings, () => true, kernels));
        return new(ready, each, world.TimeStep, steps == 0 ? null : world.TimeStep / each / scene.TimeScale, drawing);
    }

    /// <summary>剛体と関節だけのシーンを、同じ世界をたくさん並べて動かし、合計の速さを測る。</summary>
    /// <param name="budget">1行を測る時間 [s]。</param>
    /// <param name="largest">並べる世界の数の上限。</param>
    public static void RunMany(ComputeDevices devices, string folder, string only, Action<string> write, double budget = 2, int largest = 16384)
    {
        var accelerator = devices.AcceleratorFor(DeviceRole.Physics);
        write($"物理: {devices.DeviceFor(DeviceRole.Physics).Name}、CPU: {Environment.ProcessorCount} スレッド");
        write("");
        write("同じシーンの世界を並べ、世界ごとに違う操作を与えて動かす。「合計の速さ」は、すべての世界で進んだ時間の合計が、かかった時間の何倍か。");
        write("");
        write("| シーン | 世界の数 | 1ステップ ms | 1秒に進む歩数（全世界） | 合計の速さ（倍） | メモリ MB | 内訳: 姿勢と質量 ms | 内訳: 最初の接触探し ms | 内訳: 残り（力を解く・衝突・2回目からの小刻み）ms | 衝突の繰り返し（最大） |");
        write("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |");
        foreach (var file in Directory.GetFiles(folder, "*.uniphys.json").Order(StringComparer.Ordinal))
        {
            var name = Path.GetFileName(file).Replace(".uniphys.json", "");
            if (!name.Contains(only, StringComparison.OrdinalIgnoreCase))
                continue;
            try
            {
                var scene = SceneSerializer.Load(file, out _);
                var meshes = new MeshStore();
                meshes.LoadAll(scene);
                MeasureMany(scene, accelerator, meshes, name, write, budget, largest);
                Examine(scene, accelerator, meshes, name, write, budget, largest);
            }
            catch (BatchException e)
            {
                write($"| {name} | 対象外: {e.Message} | | | | | | | | |");
            }
            catch (Exception e)
            {
                // 1つのシーンの不具合で、残りの計測を止めない。
                write($"| {name} | 失敗: {e.Message.ReplaceLineEndings(" ")} | | | | | | | | |");
            }
        }
    }

    private static void MeasureMany(Scene scene, Accelerator accelerator, MeshStore meshes, string name, Action<string> write, double budget, int largest)
    {
        var contacts = 0;
        for (var worlds = 1; worlds <= largest;)
        {
            using var batch = new SceneBatch(scene, accelerator, path => meshes.Find(path)?.Mesh, worlds, contacts);
            var memory = batch.BytesPerWorld * worlds;
            for (var w = 0; w < worlds; w++)
                batch.Operate(w, new(1 - w % 5 * 0.5, w % 3 - 1, 0));
            // 初めの1歩は、計算のプログラムの準備（変換）の時間が入るので、時間を測る前に進める。
            batch.Step();
            batch.Wait();
            var clock = Stopwatch.StartNew();
            var (steps, start) = (0, 0.0);
            // 操作が効き、物が動いている状態で測る。初めの半分は数えない。
            var skipped = 0;
            for (var each = 0.0; clock.Elapsed.TotalSeconds + each < 1.5 * budget || steps == 0; steps++)
            {
                var before = clock.Elapsed.TotalSeconds;
                batch.Step();
                batch.Wait();
                each = clock.Elapsed.TotalSeconds - before;
                if (skipped == 0 && clock.Elapsed.TotalSeconds > 0.5 * budget)
                    (skipped, start) = (steps + 1, clock.Elapsed.TotalSeconds);
            }
            var step = steps > skipped ? (clock.Elapsed.TotalSeconds - start) / (steps - skipped) : clock.Elapsed.TotalSeconds / steps;
            if (batch.Failure.HasFlag(BatchFailure.TooManyContacts))
            {
                // 触れる点を覚える場所が足りなかった。増やして、同じ数で測り直す。
                contacts = 2 * Math.Max(contacts, batch.ContactLimit);
                continue;
            }
            if (batch.Failure != BatchFailure.None)
                throw new InvalidOperationException($"計算を続けられなくなりました（{batch.Failure}）");
            // 同じ状態のまま、ステップを途中で止めて繰り返し、どこに時間がかかるかを分ける。
            var pose = Partial(batch, 1, budget / 4);
            var find = Partial(batch, 2, budget / 4);
            write(string.Create(CultureInfo.InvariantCulture, $"| {name} | {worlds} | {step * 1000:G3} | {worlds / step:N0} | {worlds * batch.TimeStep / step:G3} | {memory / 1e6:F0} | {pose * 1000:G3} | {Math.Max(0, find - pose) * 1000:G3} | {Math.Max(0, step - find) * 1000:G3} | {batch.MostBounces} |"));
            // Windows は、1回の計算が2秒を超えると GPU を止める。次の数で超えそうな時と、メモリの半分を超える時は、ここで終える。
            if (step * 4 > 1 || memory * 4 > Math.Min(accelerator.MemorySize / 2, 8L << 30))
                break;
            worlds *= 4;
        }
    }

    /// <summary>速さの原因を切り分ける。同じ初めの状態から、条件を1つずつ変えて同じ数だけ進め、時間を比べる。</summary>
    private static void Examine(Scene scene, Accelerator accelerator, MeshStore meshes, string name, Action<string> write, double budget, int largest)
    {
        var steps = budget >= 1 ? 120 : 10;
        int[] sizes = largest >= 64 ? [.. new[] { 64, 1024, 4096 }.Where(n => n <= largest)] : [largest];
        write("");
        write($"原因の切り分け（{name}）。時刻0から {steps} ステップ進めた後の、{steps} ステップを測る。");
        write("");
        write("| 世界の数 | 条件 | 1ステップ ms | 小刻み（1ステップ、平均の世界） | 衝突の繰り返し（1ステップ、平均の世界） | 同（最も多い世界） |");
        write("| --- | --- | --- | --- | --- | --- |");
        foreach (var worlds in sizes)
        {
            (string Name, bool Same, bool Together, int Group, int Rounds)[] cases = [("通常", false, false, -1, 0), ("全部の世界に同じ操作", true, false, -1, 0),
                ("世界ごとにまとめて並べる", false, true, -1, 0), ("衝突をまとめて解かない", false, false, -1, 1), ("前の方式", false, false, 0, 1)];
            // 4,096 個は時間がかかるので、差が大きく出る条件だけ測る。
            foreach (var (label, same, together, group, rounds) in worlds > 1024 ? cases[..3] : cases)
            {
                using var batch = new SceneBatch(scene, accelerator, path => meshes.Find(path)?.Mesh, worlds, 0, together, group, rounds);
                void Start()
                {
                    batch.Restart();
                    for (var w = 0; w < worlds; w++)
                        batch.Operate(w, same ? new(1, 0, 0) : new(1 - w % 5 * 0.5, w % 3 - 1, 0));
                    for (var i = 0; i < steps; i++)
                        batch.Step();
                    batch.Wait();
                }
                Start();
                var clock = Stopwatch.StartNew();
                for (var i = 0; i < steps; i++)
                    batch.Step();
                batch.Wait();
                var each = clock.Elapsed.TotalSeconds / steps;
                // 回数は、同じ計算をもう一度して、1ステップごとに読み取って数える（時間は測らない）。
                Start();
                var last = Enumerable.Range(0, worlds).Select(batch.Tally).ToArray();
                var (small, sweeps, most) = (0.0, 0.0, 0.0);
                for (var i = 0; i < steps; i++)
                {
                    batch.Step();
                    batch.Wait();
                    var slowest = 0;
                    for (var w = 0; w < worlds; w++)
                    {
                        var now = batch.Tally(w);
                        (small, sweeps, slowest) = (small + now.SubSteps - last[w].SubSteps, sweeps + now.Sweeps - last[w].Sweeps, Math.Max(slowest, now.Sweeps - last[w].Sweeps));
                        last[w] = now;
                    }
                    most += slowest;
                }
                write(string.Create(CultureInfo.InvariantCulture, $"| {worlds} | {label} | {each * 1000:G3} | {small / steps / worlds:G3} | {sweeps / steps / worlds:G3} | {most / steps:G3} |"));
            }
        }
        write("");
    }

    /// <summary>ステップを stage で止めた時の、1回の時間 [s]。</summary>
    private static double Partial(SceneBatch batch, int stage, double budget)
    {
        batch.Stage = stage;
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
        while (clock.Elapsed.TotalSeconds < budget);
        var each = clock.Elapsed.TotalSeconds / steps;
        batch.Stage = 0;
        return each;
    }

    /// <summary>測りながら画面に出し、ファイルにも残す。</summary>
    /// <param name="many">同じ世界をたくさん並べた時の速さを測るか。</param>
    public static void RunToFile(ComputeDevices devices, string folder, string only, bool many = false)
    {
        var path = many ? Path.Combine(Path.GetDirectoryName(DefaultPath)!, "many.md") : DefaultPath;
        Action<ComputeDevices, string, string, Action<string>> run = many ? (d, f, o, w) => RunMany(d, f, o, w) : Run;
        Console.OutputEncoding = Encoding.UTF8;
        Directory.CreateDirectory(Path.GetDirectoryName(path)!);
        using (var file = new StreamWriter(path, false, new UTF8Encoding(true)) { AutoFlush = true })
            run(devices, folder, only, line =>
            {
                Console.WriteLine(line);
                file.WriteLine(line);
            });
        Console.WriteLine($"\n同じ表を {path} に保存しました。");
    }
}
