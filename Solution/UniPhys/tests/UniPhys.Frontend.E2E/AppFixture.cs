using System.Diagnostics;
using System.Net;
using System.Net.Sockets;
using Grpc.Net.Client;
using Microsoft.Playwright;
using UniPhys.Contracts;

namespace UniPhys.Frontend.E2E;

/// <summary>バックエンドとフロントエンドを実際の構成どおり別プロセスで起動し、ブラウザで開く。</summary>
public sealed class AppFixture : IAsyncLifetime
{
    private readonly List<Process> processes = [];
    private readonly DirectoryInfo folder = Directory.CreateTempSubdirectory("uniphys-e2e");
    private IPlaywright playwright = null!;
    private IBrowser browser = null!;
    private GrpcChannel channel = null!;
    private string url = "";

    public SceneService.SceneServiceClient Scenes { get; private set; } = null!;
    public SimulationService.SimulationServiceClient Simulation { get; private set; } = null!;
    public ViewService.ViewServiceClient View { get; private set; } = null!;
    public LearningService.LearningServiceClient Learning { get; private set; } = null!;
    /// <summary>専用の画面で起動した時のように、画面を閉じるとフロントエンドも終える。</summary>
    public bool ExitWithWindow { get; init; }
    public string Folder => folder.FullName;
    /// <summary>グループやメッシュを置く、共通のフォルダ。</summary>
    public string Parts => Path.Combine(Folder, "parts");
    public Process Frontend => processes[1];

    public async Task InitializeAsync()
    {
        Directory.CreateDirectory(Path.Combine(Folder, "groups"));
        File.Copy(Path.Combine(Root.FullName, "scenes", "groups", "car.uniphys-group.json"), Path.Combine(Folder, "groups", "car.uniphys-group.json"));
        File.Copy(Path.Combine(Root.FullName, "scenes", "groups", "drone.uniphys-group.json"), Path.Combine(Folder, "groups", "drone.uniphys-group.json"));
        // 一覧の順と表示名。
        File.Copy(Path.Combine(Root.FullName, "scenes", "groups", "index.json"), Path.Combine(Folder, "groups", "index.json"));
        int backend = FreePort(), frontend = FreePort();
        Start("Backend", $"--port={backend}", "--cpu=true", $"--folder={Folder}", $"--parts={Parts}");
        await WaitPort(backend);
        Start("Frontend", $"--port={frontend}", $"--backend=http://127.0.0.1:{backend}", $"--exit-with-window={ExitWithWindow}");
        await WaitPort(frontend);
        channel = GrpcChannel.ForAddress($"http://127.0.0.1:{backend}");
        (Scenes, Simulation, View, Learning) = (new(channel), new(channel), new(channel), new(channel));
        url = $"http://localhost:{frontend}";
        playwright = await Playwright.CreateAsync();
        browser = await playwright.Chromium.LaunchAsync();
    }

    /// <summary>空のシーンで画面を開く。</summary>
    public async Task<IPage> Open()
    {
        await Simulation.ControlAsync(new() { Action = ControlRequest.Types.Action.Reset });
        await Scenes.NewSceneAsync(new());
        await View.SetViewAsync(new() { Gizmo = GizmoKind.GizmoMove, Fps = 30 });
        // browser.NewPageAsync のページは、閉じると閉じる前の処理をせずに破棄される。
        var context = await browser.NewContextAsync(new() { ViewportSize = new() { Width = 1000, Height = 640 } });
        var page = await context.NewPageAsync();
        page.SetDefaultTimeout(8000);
        await page.GotoAsync(url);
        // 初めに届く1枚は、前のテストのシーンのことがある。その時はカメラの映像も並ぶので、消えるまで待つ。
        // 起動の直後の1枚は、描画の準備（カーネルのコンパイル）を含むので、長めに待つ。
        await page.Locator("canvas[data-frame]").First.WaitForAsync(new() { Timeout = 20_000 });
        await Assertions.Expect(page.GetByTestId("monitor")).ToHaveCountAsync(0);
        await Assertions.Expect(page.GetByTestId("node")).ToHaveCountAsync(0);
        return page;
    }

    public async Task DisposeAsync()
    {
        if (browser is not null)
            await browser.DisposeAsync();
        playwright?.Dispose();
        channel?.Dispose();
        foreach (var process in processes)
        {
            process.Kill(true);
            process.Dispose();
        }
        folder.Delete(true);
    }

    public static DirectoryInfo Root
    {
        get
        {
            var root = new DirectoryInfo(AppContext.BaseDirectory);
            while (!File.Exists(Path.Combine(root!.FullName, "UniPhys.slnx")))
                root = root.Parent;
            return root;
        }
    }

    private void Start(string name, params string[] arguments)
    {
        var configuration = new DirectoryInfo(AppContext.BaseDirectory).Parent!.Name;
        var project = Path.Combine(Root.FullName, "src", $"UniPhys.{name}");
        var info = new ProcessStartInfo("dotnet") { WorkingDirectory = project };
        info.ArgumentList.Add(Path.Combine(project, "bin", configuration, "net10.0", $"UniPhys.{name}.dll"));
        foreach (var argument in arguments)
            info.ArgumentList.Add(argument);
        processes.Add(Process.Start(info)!);
    }

    private static int FreePort()
    {
        using var listener = new TcpListener(IPAddress.Loopback, 0);
        listener.Start();
        return ((IPEndPoint)listener.LocalEndpoint).Port;
    }

    private static async Task WaitPort(int port)
    {
        for (var i = 0; i < 200; i++)
        {
            using var client = new TcpClient();
            try
            {
                await client.ConnectAsync(IPAddress.Loopback, port);
                return;
            }
            catch (SocketException)
            {
                await Task.Delay(100);
            }
        }
        throw new TimeoutException($"ポート {port} が開かない");
    }
}
