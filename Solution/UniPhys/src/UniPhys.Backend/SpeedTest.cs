using System.Diagnostics;
using System.Globalization;
using System.Text;
using UniPhys.Compute;
using UniPhys.Core;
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
        write("「速さの割合」が 1 以上なら、シーンに決めた速さで動かせる。「描画 fps」は、描画だけを続けた時の1秒あたりの枚数。");
        write("");
        write("| シーン | 準備 s | 1ステップ ms | 時間刻み s | 速さの割合 | 描画 ms | 描画 fps |");
        write("| --- | --- | --- | --- | --- | --- | --- |");
        foreach (var file in Directory.GetFiles(folder, "*.uniphys.json").Order(StringComparer.Ordinal))
        {
            var name = Path.GetFileName(file).Replace(".uniphys.json", "");
            if (!name.Contains(only, StringComparison.OrdinalIgnoreCase))
                continue;
            try
            {
                write($"| {name} | {Measure(devices, SceneSerializer.Load(file, out _))} |");
            }
            catch (Exception e)
            {
                // 1つのシーンの不具合で、残りの計測を止めない。
                write($"| {name} | 失敗: {e.Message.ReplaceLineEndings(" ")} | | | | | |");
            }
        }
    }

    private static string Measure(ComputeDevices devices, Scene scene)
    {
        var meshes = new MeshStore();
        meshes.LoadAll(scene);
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

        using var tracer = new RayTracer(devices.AcceleratorFor(DeviceRole.Rendering), meshes.Find);
        var placed = view.Place(scene);
        Image Draw() => tracer.Render(placed, Camera.Of(placed), Width, Height, surfaces: view.Surfaces, heat: view.Heat);
        Draw();
        clock.Restart();
        var drawn = 0;
        for (; drawn < Drawings && (drawn == 0 || clock.Elapsed.TotalSeconds < Budget); drawn++)
            Draw();
        var drawing = clock.Elapsed.TotalSeconds / drawn;
        return string.Create(CultureInfo.InvariantCulture, $"{ready:F1} | {each * 1000:G3} | {world.TimeStep:G3} | {(steps == 0 ? "停止" : (world.TimeStep / each / scene.TimeScale).ToString("G3", CultureInfo.InvariantCulture))} | {drawing * 1000:F0} | {1 / drawing:F1}");
    }

    /// <summary>測りながら画面に出し、ファイルにも残す。</summary>
    public static void RunToFile(ComputeDevices devices, string folder, string only)
    {
        Console.OutputEncoding = Encoding.UTF8;
        Directory.CreateDirectory(Path.GetDirectoryName(DefaultPath)!);
        using (var file = new StreamWriter(DefaultPath, false, new UTF8Encoding(true)) { AutoFlush = true })
            Run(devices, folder, only, line =>
            {
                Console.WriteLine(line);
                file.WriteLine(line);
            });
        Console.WriteLine($"\n同じ表を {DefaultPath} に保存しました。");
    }
}
