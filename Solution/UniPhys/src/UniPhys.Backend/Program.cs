using Microsoft.AspNetCore.Server.Kestrel.Core;
using UniPhys.Backend;
using UniPhys.Compute;

var builder = WebApplication.CreateBuilder(args);
// 1台の PC で1人が使う前提なので、外からはつながせない。
var port = builder.Configuration.GetValue("port", 5210);
builder.WebHost.ConfigureKestrel(k => k.ListenLocalhost(port, o => o.Protocols = HttpProtocols.Http2));
builder.Services.AddGrpc(o =>
{
    o.Interceptors.Add<ArgumentInterceptor>();
    o.MaxReceiveMessageSize = 16 * 1024 * 1024;
});
var cpuOnly = builder.Configuration.GetValue("cpu", false);
builder.Services.AddSingleton(_ => new ComputeDevices(cpuOnly));
builder.Services.AddSingleton<MeshStore>();
builder.Services.AddSingleton<Engine>();

var app = builder.Build();
app.MapGet("/health", () => "ok");
app.MapGrpcService<SceneApi>();
app.MapGrpcService<SimulationApi>();
app.MapGrpcService<ViewApi>();
app.MapGrpcService<StreamApi>();
app.MapGrpcService<DeviceApi>();

// 計算が止まったまま画面だけ動き続けないよう、異常があれば記録して終了する。
var engine = app.Services.GetRequiredService<Engine>();
_ = engine.Failed.Task.ContinueWith(t =>
{
    app.Logger.LogCritical(t.Result, "計算スレッドが異常終了しました");
    Environment.ExitCode = 1;
    app.Lifetime.StopApplication();
}, TaskScheduler.Default);
app.Run();

public partial class Program;
