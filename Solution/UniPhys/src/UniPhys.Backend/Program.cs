using Microsoft.AspNetCore.Server.Kestrel.Core;
using UniPhys.Backend;
using UniPhys.Compute;

// Windows の待ち時間は既定で約16ミリ秒単位のため、60fps の時刻に合わせられるよう1ミリ秒単位にする。
if (OperatingSystem.IsWindows())
    TimeBeginPeriod(1);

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
// CPU だけで動かす時（テストなど）は、PC の設定を読み書きしない。
builder.Services.AddSingleton(s => new DeviceSettings(cpuOnly ? null : DeviceSettings.DefaultPath, s.GetRequiredService<ILogger<DeviceSettings>>()));
builder.Services.AddSingleton(s =>
{
    var devices = new ComputeDevices(cpuOnly);
    s.GetRequiredService<DeviceSettings>().Apply(devices);
    return devices;
});
builder.Services.AddSingleton<MeshStore>();
builder.Services.AddSingleton<Engine>();
builder.Services.AddSingleton<MediumNeeds>();

// 周りの光に使う画像は、シーンのフォルダの surroundings と、同梱の物から選ぶ。
UniPhys.Rendering.Skies.Folders.Enqueue(Path.GetFullPath(Path.Combine(builder.Configuration["folder"] is { Length: > 0 } scenes ? scenes : "scenes", "surroundings")));
UniPhys.Rendering.Skies.Folders.Enqueue(Path.Combine(AppContext.BaseDirectory, "surroundings"));
var app = builder.Build();
if (builder.Configuration["measure"] is { } chosen)
{
    Environment.ExitCode = Measurement.Run(builder.Configuration["folder"] ?? "scenes", chosen, builder.Configuration["out"], cpuOnly);
    return;
}
if (builder.Configuration["measure-one"] is { } one)
{
    Measurement.RunOne(one, builder.Configuration["out"]!, cpuOnly, builder.Configuration.GetValue<bool>("quick"));
    return;
}
if (builder.Configuration["yardstick"] is { } measured)
{
    Environment.ExitCode = Yardstick.Run(builder.Configuration["folder"] ?? "scenes", builder.Configuration["out"]!, measured == "all" ? "" : measured);
    return;
}
if (builder.Configuration["yardstick-one"] is { } measuredOne)
{
    Yardstick.RunOne(measuredOne, builder.Configuration["out"]!, app.Services.GetRequiredService<ComputeDevices>(), app.Services.GetRequiredService<MeshStore>());
    return;
}
if (builder.Configuration["survey"] is { } surveyed)
{
    Environment.ExitCode = Survey.Run(builder.Configuration["folder"] ?? "scenes", builder.Configuration["out"]!, cpuOnly, surveyed == "all" ? "" : surveyed);
    return;
}
if (builder.Configuration["survey-one"] is { } surveyedOne)
{
    Survey.RunOne(surveyedOne, builder.Configuration["out"]!, app.Services.GetRequiredService<ComputeDevices>());
    return;
}
if (builder.Configuration["diagnose"] is { } diagnosed)
{
    Environment.ExitCode = Diagnosis.Run(diagnosed, builder.Configuration["out"]!, app.Services.GetRequiredService<ComputeDevices>());
    return;
}
if (builder.Configuration["speed"] is { } only)
{
    SpeedTest.RunToFile(app.Services.GetRequiredService<ComputeDevices>(), builder.Configuration["folder"] ?? "scenes", only);
    return;
}
if (builder.Configuration["many"] is { } part)
{
    SpeedTest.RunToFile(app.Services.GetRequiredService<ComputeDevices>(), builder.Configuration["folder"] ?? "scenes", part, many: true);
    return;
}
app.MapGet("/health", () => "ok");
app.MapGrpcService<SceneApi>();
app.MapGrpcService<SimulationApi>();
app.MapGrpcService<ViewApi>();
app.MapGrpcService<StreamApi>();
app.MapGrpcService<DeviceApi>();
app.MapGrpcService<OutputApi>();
app.MapGrpcService<LearningApi>();

// 計算が止まったまま画面だけ動き続けないよう、異常があれば記録して終了する。
var engine = app.Services.GetRequiredService<Engine>();
_ = engine.Failed.Task.ContinueWith(t =>
{
    app.Logger.LogCritical(t.Result, "計算スレッドが異常終了しました");
    Environment.ExitCode = 1;
    app.Lifetime.StopApplication();
}, TaskScheduler.Default);
if (builder.Configuration["scene"] is { Length: > 0 } scene)
{
    var result = await SceneApi.Load(engine, scene);
    if (result.Status != UniPhys.Contracts.Status.Applied)
        app.Logger.LogError("シーン {Scene} を開けません: {Reason}", scene, result.Message.Ja);
}
app.Run();

public partial class Program
{
    [System.Runtime.InteropServices.DllImport("winmm.dll", EntryPoint = "timeBeginPeriod")]
    private static extern uint TimeBeginPeriod(uint milliseconds);
}
