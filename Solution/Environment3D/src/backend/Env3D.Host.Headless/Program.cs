// Env3D.Host.Headless: 開発・テスト用のコンソールホスト。
// 使い方: Env3D.Host.Headless [--port 5170] [--device auto|cuda|opencl|cpu] [--www <フロントの dist>]
using Env3D.Compute;
using Env3D.Core.Scene;
using Env3D.Server;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;

var port = 5170;
string? www = null;
var device = DevicePreference.Auto;
for (int i = 0; i < args.Length; i++)
{
    switch (args[i])
    {
        case "--port": port = int.Parse(args[++i], System.Globalization.CultureInfo.InvariantCulture); break;
        case "--www": www = args[++i]; break;
        case "--device": device = ComputeDevice.ParsePreference(args[++i]); break;
    }
}
www ??= FindWebRoot();

using var dev = ComputeDevice.Create(device);
using var host = new SimulationHost([], dev);
var hub = new DiagnosticsHub();
var monitor = new InvariantMonitor(host, hub);
_ = new ApproximationRegistry(host, hub);
host.Load(new SceneDocument());

await using var server = new Env3DServer(host, hub, monitor, new ServerOptions { Port = port, WebRoot = www });
await server.StartAsync();
Console.WriteLine($"Env3D: http://127.0.0.1:{server.Port}/  (デバイス: {dev.Kind} {dev.Name}, フロント: {www ?? "なし"})");
Console.WriteLine("終了するには Ctrl+C");
var done = new TaskCompletionSource();
Console.CancelKeyPress += (_, e) => { e.Cancel = true; done.TrySetResult(); };
await done.Task;

// 実行ファイルの近く、またはリポジトリの src/frontend/dist を探す
static string? FindWebRoot()
{
    var dir = new DirectoryInfo(AppContext.BaseDirectory);
    var near = Path.Combine(dir.FullName, "wwwroot");
    if (Directory.Exists(near)) return near;
    for (; dir is not null; dir = dir.Parent)
    {
        var p = Path.Combine(dir.FullName, "src", "frontend", "dist");
        if (Directory.Exists(p)) return p;
    }
    return null;
}
