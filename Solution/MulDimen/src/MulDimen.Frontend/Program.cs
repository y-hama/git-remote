using Grpc.Net.Client;
using MulDimen.Contracts;
using MulDimen.Frontend.Components;
using MulDimen.Frontend.Services;

var builder = WebApplication.CreateBuilder(args);
// 1台の PC で1人が使う前提なので、外からはつながせない。
builder.WebHost.ConfigureKestrel(k => k.ListenLocalhost(builder.Configuration.GetValue("port", 5300)));
builder.WebHost.UseStaticWebAssets();
builder.Services.AddRazorComponents().AddInteractiveServerComponents();
builder.Services.AddSingleton(_ => GrpcChannel.ForAddress(builder.Configuration["backend"] ?? "http://127.0.0.1:5310", new()
{
    // 4K の画像でも受け取れるよう、大きさの上限を外す。相手は同じ PC の自分のバックエンドだけ。
    MaxReceiveMessageSize = null,
}));
builder.Services.AddSingleton(s => new Viewer.ViewerClient(s.GetRequiredService<GrpcChannel>()));
builder.Services.AddSingleton<WindowLifetime>();
builder.Services.AddSingleton<ViewerState>();
builder.Services.AddHostedService(s => s.GetRequiredService<ViewerState>());

var app = builder.Build();
app.UseWebSockets();
app.UseAntiforgery();
app.MapStaticAssets();
app.MapPost("/closing", (HttpContext context, WindowLifetime window) =>
{
    if (!ViewportSocket.IsSameOrigin(context))
        return Results.StatusCode(StatusCodes.Status403Forbidden);
    window.Closing();
    return Results.NoContent();
});
app.Map("/viewport", ViewportSocket.Handle);
app.MapRazorComponents<App>().AddInteractiveServerRenderMode();
app.Run();
