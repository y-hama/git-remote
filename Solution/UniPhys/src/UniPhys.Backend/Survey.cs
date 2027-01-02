using System.Diagnostics;
using System.Globalization;
using System.Text;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Rendering;

namespace UniPhys.Backend;

/// <summary>
/// フォルダのすべてのシーンを、アプリと同じ細かさと、選ばれているデバイスで動かして、落ちるか、準備の時間、
/// 1秒ぶんの計算の時間、描画1枚の時間を表にする。シーンごとに別のプロセスで動かすので、1つが落ちても残りは続く。
/// </summary>
public static class Survey
{
    private const int Width = 1280, Height = 720;
    /// <summary>進める時刻 [s] と、それにかける時間の上限 [s]。</summary>
    private const double Until = 1, Budget = 40;
    private static readonly TimeSpan Limit = TimeSpan.FromMinutes(4);

    public static int Run(string folder, string output, bool cpuOnly, string only)
    {
        Console.OutputEncoding = Encoding.UTF8;
        var files = Measurement.Files(folder, only, false);
        var table = new StringBuilder($"# 場面の一覧（{DateTime.Now.ToString("yyyy-MM-dd HH:mm", CultureInfo.InvariantCulture)}、{files.Count} 個）\n\n" +
            "| 場面 | 失敗 | 計算の準備 [s] | 1秒ぶんの計算 [s] | 進めた時刻 [s] | 1歩の最大 [s] | 描画の準備 [s] | 描画1枚 [s] |\n|---|---|---|---|---|---|---|---|\n");
        var one = output + ".one";
        for (var i = 0; i < files.Count; i++)
        {
            var name = Path.GetFileName(files[i]).Replace(".uniphys.json", "");
            Console.Write($"[{i + 1}/{files.Count}] {name} ... ");
            File.Delete(one);
            var start = new ProcessStartInfo(Environment.ProcessPath!);
            if (Path.GetFileNameWithoutExtension(Environment.ProcessPath!) == "dotnet")
                start.ArgumentList.Add(typeof(Survey).Assembly.Location);
            foreach (var argument in new[] { $"--survey-one={Path.GetFullPath(files[i])}", $"--out={one}", $"--cpu={cpuOnly}", $"--folder={Path.GetFullPath(folder)}", $"--contentRoot={AppContext.BaseDirectory}" })
                start.ArgumentList.Add(argument);
            using var process = Process.Start(start)!;
            string? ended = null;
            if (!process.WaitForExit(Limit))
            {
                process.Kill(true);
                process.WaitForExit();
                ended = $"{Limit.TotalMinutes:F0} 分で打ち切り";
            }
            else if (process.ExitCode != 0)
                ended = $"異常終了 {process.ExitCode}";
            var found = File.Exists(one) ? File.ReadAllLines(one).Select(l => l.Split('=', 2)).Where(p => p.Length == 2).GroupBy(p => p[0]).ToDictionary(g => g.Key, g => g.Last()[1]) : [];
            string Get(string key) => found.GetValueOrDefault(key, "-");
            var failure = string.Join("、", new[] { ended, found.GetValueOrDefault("failure"), ended is not null ? $"{Get("stage")}の途中" : null }.Where(s => s is not null));
            table.Append($"| {name} | {(failure.Length == 0 ? "なし" : failure.Replace('|', '/'))} | {Get("prepare")} | {Get("second")} | {Get("reached")} | {Get("longest")} | {Get("drawPrepare")} | {Get("frame")} |\n");
            File.WriteAllText(output, table.ToString(), new UTF8Encoding(true));
            Console.WriteLine(failure.Length == 0 ? $"1秒ぶん {Get("second")} s" : failure);
        }
        File.Delete(one);
        return 0;
    }

    public static void RunOne(string file, string output, ComputeDevices devices)
    {
        void Put(string key, string value) => File.AppendAllText(output, $"{key}={value.ReplaceLineEndings(" ")}\n");
        static string Text(double value) => value.ToString("0.00", CultureInfo.InvariantCulture);
        try
        {
            Put("stage", "読み込み");
            var scene = SceneSerializer.Load(file, out _);
            var meshes = new MeshStore();
            meshes.LoadAll(scene);
            Put("stage", "計算の準備");
            var clock = Stopwatch.StartNew();
            var accelerator = devices.AcceleratorFor(DeviceRole.Physics);
            using var world = Worlds.Create(scene, accelerator, meshes, WorldDetail.For(accelerator).At(scene.Detail));
            Put("prepare", Text(clock.Elapsed.TotalSeconds));
            Put("stage", "計算");
            var (reached, longest) = (0.0, 0.0);
            var step = new Stopwatch();
            clock.Restart();
            while (reached < Until - 1e-9 && world.Halt is null && clock.Elapsed.TotalSeconds < Budget)
            {
                step.Restart();
                world.Step();
                longest = Math.Max(longest, step.Elapsed.TotalSeconds);
                reached += world.TimeStep;
            }
            var view = world.Look();
            var spent = clock.Elapsed.TotalSeconds;
            Put("reached", Text(reached));
            // 上限で打ち切った時は、そこまでの速さから求める。
            Put("second", reached > 0 ? Text(spent / reached) : "-");
            Put("longest", Text(longest));
            if (world.Halt is { } halt)
                Put("failure", $"計算が停止: {halt.Ja}");
            else if (!double.IsFinite(view.Total.TotalEnergy))
                Put("failure", "エネルギーが数でなくなりました");
            Put("stage", "描画の準備");
            var placed = view.Place(scene);
            clock.Restart();
            using var tracer = new RayTracer(devices.AcceleratorFor(DeviceRole.Rendering), meshes.Find);
            tracer.PrepareSmoothing();
            void Draw() => tracer.Render(placed, Camera.Of(placed), Width, Height, surfaces: view.Surfaces, heat: view.Heat, smooth: scene.View.Denoise, playing: true);
            Draw();
            Put("drawPrepare", Text(clock.Elapsed.TotalSeconds));
            Put("stage", "描画");
            clock.Restart();
            Draw();
            Draw();
            Put("frame", Text(clock.Elapsed.TotalSeconds / 2));
        }
        catch (Exception e)
        {
            Put("failure", $"{e.GetType().Name}: {e.Message}");
            File.AppendAllText(Path.ChangeExtension(output, null) + ".errors.txt", $"== {Path.GetFileName(file)}\n{e}\n");
        }
    }
}
