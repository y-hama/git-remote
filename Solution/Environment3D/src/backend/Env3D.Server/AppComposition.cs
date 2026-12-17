using Env3D.Compute;
using Env3D.Rendering;
using Env3D.Core.Scene;
using Env3D.Simulation.Control;
using Env3D.Simulation.Diagnostics;
using Env3D.Simulation.Modules;
using Env3D.Simulation.Persistence;

namespace Env3D.Server;

/// <summary>起動時の設定 (コマンドライン引数から作る)。</summary>
public sealed class AppOptions
{
    public int Port { get; set; } = 5170;
    public string? WebRoot { get; set; }
    public DevicePreference Device { get; set; } = DevicePreference.Auto;
    public bool Dev { get; set; }
    /// <summary>シーンファイルの置き場 (省略時は SceneFiles.FindRoot)。</summary>
    public string? ScenesRoot { get; set; }
    /// <summary>高解像度出力の置き場 (省略時は 書類/Environment3D/exports)。</summary>
    public string? ExportsRoot { get; set; }

    /// <summary>--port N / --www パス / --device 種類 / --dev を読む。</summary>
    public static AppOptions Parse(string[] args, int defaultPort)
    {
        var o = new AppOptions { Port = defaultPort };
        for (int i = 0; i < args.Length; i++)
        {
            switch (args[i])
            {
                case "--port": o.Port = int.Parse(args[++i], System.Globalization.CultureInfo.InvariantCulture); break;
                case "--www": o.WebRoot = args[++i]; break;
                case "--device": o.Device = ComputeDevice.ParsePreference(args[++i]); break;
                case "--dev": o.Dev = true; break;
                case "--scenes": o.ScenesRoot = args[++i]; break;
                case "--exports": o.ExportsRoot = args[++i]; break;
            }
        }
        return o;
    }
}

/// <summary>
/// アプリ全体の組み立て (デバイス・シミュレーション・監視・操作履歴・サーバ)。
/// ヘッドレスホストと Windows ホストで共通に使う。破棄はシミュレーション → サーバ → デバイスの順。
/// </summary>
public sealed class AppComposition : IAsyncDisposable
{
    private AppComposition(ComputeDevice device, SimulationHost host, DiagnosticsHub hub, InvariantMonitor monitor,
        ApproximationRegistry approximations, RunLog runLog, Env3DServer server, string? webRoot, RenderLoop render)
    {
        Render = render;
        Device = device; Host = host; Diagnostics = hub; Monitor = monitor; Approximations = approximations;
        RunLog = runLog; Server = server; WebRoot = webRoot;
    }

    public ComputeDevice Device { get; }
    public SimulationHost Host { get; }
    public DiagnosticsHub Diagnostics { get; }
    public InvariantMonitor Monitor { get; }
    public ApproximationRegistry Approximations { get; }
    public RunLog RunLog { get; }
    public Env3DServer Server { get; }
    public RenderLoop Render { get; }
    public string? WebRoot { get; }
    public Uri Url => new($"http://127.0.0.1:{Server.Port}/");

    /// <param name="sharedPlatform">共有メモリ転送路の実体 (Windows ホストのみ)。</param>
    public static async Task<AppComposition> StartAsync(AppOptions options, IEnumerable<IPhysicsModule> modules, ISharedBufferPlatform? sharedPlatform = null)
    {
        var webRoot = options.WebRoot ?? FindWebRoot();
        var device = ComputeDevice.Create(options.Device);
        var host = new SimulationHost(modules, device);
        var hub = new DiagnosticsHub();
        var monitor = new InvariantMonitor(host, hub);
        var apx = new ApproximationRegistry(host, hub);
        var log = new RunLog(host);
        var scene = new SceneDocument();
        host.Load(scene);
        var files = new SceneFiles(options.ScenesRoot ?? SceneFiles.FindRoot());
        var editor = new SceneEditor(host) { DisplayPath = files.Display };
        var sceneSource = new SceneRenderSource(host, msg => hub.Raise(Severity.Warning, "render", msg, host.Step), () => editor.SceneDirectory);
        var tracer = new RayTracer(device.Accelerator);
        tracer.ImageError += (_, msg) => hub.Raise(Severity.Warning, "render", msg, host.Step);
        var render = new RenderLoop(tracer, sceneSource.View);
        render.SetCamera(CameraState.LookAt(scene.Camera.Position, scene.Camera.Target, scene.Camera.FovYDeg));
        var server = new Env3DServer(host, hub, monitor, new ServerOptions { Port = options.Port, WebRoot = webRoot, ExportsRoot = options.ExportsRoot }, render, apx);
        server.SharedPlatform = sharedPlatform;
        server.SceneEditor = editor;
        server.SceneSource = sceneSource;
        server.SceneFiles = files;
        server.Exporter = new Rendering.Export.ImageExporter(device.Accelerator);
        server.RunLog = log;
        try
        {
            await server.StartAsync();
            render.Start();
        }
        catch
        {
            render.Dispose();
            await server.DisposeAsync();
            host.Dispose();
            device.Dispose();
            throw;
        }
        return new AppComposition(device, host, hub, monitor, apx, log, server, webRoot, render);
    }

    /// <summary>実行ファイルの隣の wwwroot、なければ上位フォルダの src/frontend/dist を探す。</summary>
    public static string? FindWebRoot()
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

    public async ValueTask DisposeAsync()
    {
        // シミュレーション → 描画 → サーバの順に止める
        Host.Pause();
        Render.Stop();
        await Server.DisposeAsync();
        Render.Dispose();
        Host.Dispose();
        Device.Dispose();
    }
}
