using Microsoft.AspNetCore.Server.Kestrel.Core;
using MulDimen.Backend;
using MulDimen.Core;
using MulDimen.Rendering;

// Windows の待ち時間は既定で約16ミリ秒単位のため、30fps の時刻に合わせられるよう1ミリ秒単位にする。
if (OperatingSystem.IsWindows())
    TimeBeginPeriod(1);

var builder = WebApplication.CreateBuilder(args);
// 1台の PC で1人が使う前提なので、外からはつながせない。
var port = builder.Configuration.GetValue("port", 5310);
builder.WebHost.ConfigureKestrel(k => k.ListenLocalhost(port, o => o.Protocols = HttpProtocols.Http2));
builder.Services.AddGrpc();
var cpuOnly = builder.Configuration.GetValue("cpu", false);
builder.Services.AddSingleton(_ => new ComputeDevice(cpuOnly));
builder.Services.AddSingleton<Engine>();
builder.Services.AddHostedService(s => s.GetRequiredService<Engine>());

var app = builder.Build();
app.MapGrpcService<ViewerApi>();

if (builder.Configuration["scene"] is { Length: > 0 } path)
{
    var engine = app.Services.GetRequiredService<Engine>();
    try
    {
        engine.Open(SceneFile.Parse(File.ReadAllText(path)));
    }
    catch (Exception e) when (e is FormatException or IOException or UnauthorizedAccessException)
    {
        app.Logger.LogError(e, "{Path} を開けない", path);
        var reason = e switch
        {
            FormatException => e.Message,
            FileNotFoundException or DirectoryNotFoundException => "ファイルが見つかりません。",
            _ => "ファイルを読めません。",
        };
        engine.Notify($"{Path.GetFileName(path)} を開けません。{reason}");
    }
}
app.Run();

public partial class Program
{
    [System.Runtime.InteropServices.DllImport("winmm.dll", EntryPoint = "timeBeginPeriod")]
    private static extern uint TimeBeginPeriod(uint milliseconds);
}
