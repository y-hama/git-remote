using Microsoft.AspNetCore.Components.Web;
using System.Buffers.Binary;
using System.Diagnostics;
using System.Net;
using System.Net.WebSockets;
using System.Runtime.InteropServices;
using Env3D.Spike.Web.Components;

var builder = WebApplication.CreateBuilder(args);
builder.WebHost.ConfigureKestrel(k => k.Listen(IPAddress.Loopback, int.Parse(Environment.GetEnvironmentVariable("SPIKE_PORT") ?? "5190")));

builder.WebHost.UseStaticWebAssets();
// 起動モード: page = Razor ページ型 (入力・画像の計測用)、dock = JS シェル (dockview) + Razor パネルをカスタム要素で載せる検証用。
// 2 つの Blazor モデルは /_blazor/initializers が衝突するので同時には使えない (実際の設計ではどちらかを選ぶ)
var dock = (Environment.GetEnvironmentVariable("SPIKE_MODE") ?? "page") == "dock";
if (dock) builder.Services.AddServerSideBlazor(o => o.RootComponents.RegisterCustomElement<Panel>("e3d-panel"));
else builder.Services.AddRazorComponents().AddInteractiveServerComponents();

var app = builder.Build();
app.MapStaticAssets();
app.UseWebSockets();
if (!dock) app.UseAntiforgery();

// 画像の専用経路 (本番の /ws/frames に相当)。合成した RGBA8 を 64 バイトのヘッダ付きで約 60fps で送る
app.Map("/ws/frames", async ctx =>
{
    if (!ctx.WebSockets.IsWebSocketRequest) { ctx.Response.StatusCode = 400; return; }
    int w = int.Parse(ctx.Request.Query["w"].FirstOrDefault() ?? "1280"), h = int.Parse(ctx.Request.Query["h"].FirstOrDefault() ?? "720");
    using var ws = await ctx.WebSockets.AcceptWebSocketAsync();
    var buf = new byte[64 + w * h * 4];
    var pxMem = buf.AsMemory(64);
    var sw = Stopwatch.StartNew();
    long seq = 0, next = 0, acked = 0, sent = 0, skipped = 0;
    // 本番の frame.done 相当: クライアントが 1 枚表示するごとに 1 バイトの応答を返す。未応答が 2 枚を超えたら送らない (捨てる)
    _ = Task.Run(async () => { var rb = new byte[16]; try { while (ws.State == WebSocketState.Open) { var r = await ws.ReceiveAsync(rb, ctx.RequestAborted); if (r.MessageType == WebSocketMessageType.Close) break; Interlocked.Increment(ref acked); } } catch { } });
    while (ws.State == WebSocketState.Open && !ctx.RequestAborted.IsCancellationRequested)
    {
        if (Interlocked.Read(ref sent) - Interlocked.Read(ref acked) >= 2) { skipped++; next += 1000 / 60; var w0 = next - sw.ElapsedMilliseconds; if (w0 > 0) await Task.Delay((int)w0); continue; }
        BinaryPrimitives.WriteUInt32LittleEndian(buf, 0x33444E45);
        BinaryPrimitives.WriteInt32LittleEndian(buf.AsSpan(4), 1);
        BinaryPrimitives.WriteInt64LittleEndian(buf.AsSpan(8), ++seq);
        BinaryPrimitives.WriteInt32LittleEndian(buf.AsSpan(16), w);
        BinaryPrimitives.WriteInt32LittleEndian(buf.AsSpan(20), h);
        BinaryPrimitives.WriteDoubleLittleEndian(buf.AsSpan(32), (DateTime.UtcNow - DateTime.UnixEpoch).TotalMilliseconds);
        MemoryMarshal.Cast<byte, uint>(pxMem.Span).Fill(0xFF000000u | (uint)((seq * 3) & 0xFF) << 16 | 0x40u << 8 | 0x20u);
        try { await ws.SendAsync(buf, WebSocketMessageType.Binary, true, ctx.RequestAborted); Interlocked.Increment(ref sent); } catch { break; }
        next += 1000 / 60;
        var wait = next - sw.ElapsedMilliseconds;
        if (wait > 0) await Task.Delay((int)wait);
    }
});

if (dock) app.MapBlazorHub();
else app.MapRazorComponents<App>().AddInteractiveServerRenderMode();
app.Run();
