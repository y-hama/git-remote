using System.Diagnostics;
using System.Net;
using System.Net.Sockets;
using Microsoft.Playwright;

// CPU での描画が重く、同時に動かすと互いに遅れて待ち時間を超える。
[assembly: CollectionBehavior(DisableTestParallelization = true)]

namespace MulDimen.Frontend.E2E;

/// <summary>バックエンドとフロントエンドを実際の構成どおり別プロセスで起動し、ブラウザで開く。</summary>
public sealed class AppFixture : IAsyncLifetime
{
    private readonly List<Process> processes = [];
    private IPlaywright playwright = null!;
    private IBrowser browser = null!;
    private string url = "";

    /// <summary>専用の画面で起動した時のように、画面を閉じるとフロントエンドも終える。</summary>
    public bool ExitWithWindow { get; init; }
    public Process Frontend => processes[1];

    public async Task InitializeAsync()
    {
        int backend = FreePort(), frontend = FreePort();
        Start("Backend", $"--port={backend}", "--cpu=true");
        await WaitPort(backend);
        Start("Frontend", $"--port={frontend}", $"--backend=http://127.0.0.1:{backend}", $"--exit-with-window={ExitWithWindow}");
        await WaitPort(frontend);
        url = $"http://localhost:{frontend}";
        playwright = await Playwright.CreateAsync();
        browser = await playwright.Chromium.LaunchAsync();
    }

    public async Task<IPage> Open()
    {
        // browser.NewPageAsync のページは、閉じると閉じる前の処理をせずに破棄される。
        var context = await browser.NewContextAsync(new() { ViewportSize = new() { Width = 900, Height = 560 } });
        var page = await context.NewPageAsync();
        page.SetDefaultTimeout(8000);
        await page.GotoAsync(url);
        // 初めの1枚は、画面の大きさが伝わる前のことがある。大きさの合った画像が届くまで待つ。
        await page.WaitForFunctionAsync("() => { const c = document.querySelector('canvas[data-frame]'); return c && c.width === c.parentElement.clientWidth && c.height === c.parentElement.clientHeight; }");
        await page.GetByTestId("shape").WaitForAsync();
        return page;
    }

    public async Task DisposeAsync()
    {
        if (browser is not null)
            await browser.DisposeAsync();
        playwright?.Dispose();
        foreach (var process in processes)
        {
            process.Kill(true);
            process.Dispose();
        }
    }

    private void Start(string name, params string[] arguments)
    {
        var configuration = new DirectoryInfo(AppContext.BaseDirectory).Parent!.Name;
        var root = new DirectoryInfo(AppContext.BaseDirectory);
        while (!File.Exists(Path.Combine(root!.FullName, "MulDimen.slnx")))
            root = root.Parent;
        var project = Path.Combine(root.FullName, "src", $"MulDimen.{name}");
        var info = new ProcessStartInfo("dotnet") { WorkingDirectory = project };
        info.ArgumentList.Add(Path.Combine(project, "bin", configuration, "net10.0", $"MulDimen.{name}.dll"));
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
        for (var i = 0; i < 150; i++)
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
