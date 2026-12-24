using Grpc.Net.Client;
using UniPhys.Frontend.Components;
using UniPhys.Frontend.Services;

var builder = WebApplication.CreateBuilder(args);
builder.WebHost.ConfigureKestrel(k => k.ListenLocalhost(builder.Configuration.GetValue("port", 5200)));
builder.WebHost.UseStaticWebAssets();
builder.Services.AddRazorComponents().AddInteractiveServerComponents()
    // コードのエディタは、書いたコードの全体を送ってくる。
    .AddHubOptions(o => o.MaximumReceiveMessageSize = 1024 * 1024);
builder.Services.AddSingleton(_ => GrpcChannel.ForAddress(builder.Configuration["backend"] ?? "http://127.0.0.1:5210", new()
{
    // 8K の画像でも受け取れるよう、大きさの上限を外す。相手は同じ PC の自分のバックエンドだけ。
    MaxReceiveMessageSize = null,
}));
builder.Services.AddSingleton<WindowLifetime>();
builder.Services.AddSingleton<AppState>();
builder.Services.AddHostedService(s => s.GetRequiredService<AppState>());

var app = builder.Build();
app.UseWebSockets();
app.UseAntiforgery();
app.MapStaticAssets();
app.MapGet("/health", () => "ok");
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
