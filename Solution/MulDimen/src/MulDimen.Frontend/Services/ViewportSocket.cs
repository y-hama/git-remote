using System.Buffers.Binary;
using System.Net.WebSockets;
using System.Text.Json;
using Grpc.Core;
using MulDimen.Contracts;

namespace MulDimen.Frontend.Services;

/// <summary>
/// 描画領域の中継。画像をブラウザへ、マウスの操作をバックエンドへ送る。
/// ブラウザが前の画像を表示し終えるまで次を送らず、その間に届いた画像は最新の1枚にまとめる。
/// </summary>
public static class ViewportSocket
{
    private sealed record Input(string Type, double Dx, double Dy, int Width, int Height);

    private static readonly JsonSerializerOptions Json = new(JsonSerializerDefaults.Web);

    public static async Task Handle(HttpContext context, ViewerState state, Viewer.ViewerClient viewer, WindowLifetime window, IHostApplicationLifetime lifetime)
    {
        if (!context.WebSockets.IsWebSocketRequest || !IsSameOrigin(context))
        {
            context.Response.StatusCode = StatusCodes.Status403Forbidden;
            return;
        }
        using var socket = await context.WebSockets.AcceptWebSocketAsync();
        using var stop = CancellationTokenSource.CreateLinkedTokenSource(context.RequestAborted, lifetime.ApplicationStopping);
        using var ready = new SemaphoreSlim(1);
        var frames = SendFrames(socket, viewer, ready, stop.Token);
        var inputs = ReceiveInputs(socket, state, ready, stop.Token);
        window.Connected();
        try
        {
            await Task.WhenAny(frames, inputs);
            await stop.CancelAsync();
            await Task.WhenAll(frames, inputs);
        }
        catch (Exception e) when (e is OperationCanceledException or WebSocketException or RpcException)
        {
            // ブラウザ側は切断を見て、つなぎ直す。
        }
        finally
        {
            window.Disconnected();
        }
    }

    /// <summary>他のサイトのページから操作されないよう、同じ配信元だけを受け付ける。</summary>
    public static bool IsSameOrigin(HttpContext context) =>
        Uri.TryCreate(context.Request.Headers.Origin, UriKind.Absolute, out var origin) && origin.Authority == context.Request.Host.Value;

    private static async Task SendFrames(WebSocket socket, Viewer.ViewerClient viewer, SemaphoreSlim ready, CancellationToken stop)
    {
        using var call = viewer.Frames(new(), cancellationToken: stop);
        using var arrived = new SemaphoreSlim(0);
        var gate = new Lock();
        Frame? pending = null;
        async Task Read()
        {
            try
            {
                await foreach (var frame in call.ResponseStream.ReadAllAsync(stop))
                {
                    lock (gate)
                        pending = frame;
                    arrived.Release();
                }
            }
            finally
            {
                arrived.Release();
            }
        }
        var reading = Read();
        try
        {
            while (true)
            {
                await ready.WaitAsync(stop);
                Frame? frame;
                do
                {
                    await arrived.WaitAsync(stop);
                    lock (gate)
                        (frame, pending) = (pending, null);
                    if (frame is null && reading.IsCompleted)
                        return;
                }
                while (frame is null);
                await socket.SendAsync(Encode(frame), WebSocketMessageType.Binary, true, stop);
            }
        }
        finally
        {
            // 受信が終わってから、使っている物を捨てる。
            call.Dispose();
            await reading.ConfigureAwait(ConfigureAwaitOptions.SuppressThrowing);
        }
    }

    /// <summary>[番号 int64 LE][版 int64 LE][時刻 double LE][JPEG]。</summary>
    private static byte[] Encode(Frame f)
    {
        var bytes = new byte[24 + f.Jpeg.Length];
        BinaryPrimitives.WriteInt64LittleEndian(bytes, f.Number);
        BinaryPrimitives.WriteInt64LittleEndian(bytes.AsSpan(8), f.Revision);
        BinaryPrimitives.WriteDoubleLittleEndian(bytes.AsSpan(16), f.Time);
        f.Jpeg.Span.CopyTo(bytes.AsSpan(24));
        return bytes;
    }

    private static async Task ReceiveInputs(WebSocket socket, ViewerState state, SemaphoreSlim ready, CancellationToken stop)
    {
        var buffer = new byte[4096];
        while (true)
        {
            var message = await socket.ReceiveAsync(buffer, stop);
            if (message.MessageType == WebSocketMessageType.Close || !message.EndOfMessage)
                return;
            var input = JsonSerializer.Deserialize<Input>(buffer.AsSpan(0, message.Count), Json)!;
            Command? command = input.Type switch
            {
                "size" => new() { Resize = new() { Width = input.Width, Height = input.Height } },
                "orbit" => Move(MoveCamera.Types.Kind.Orbit, input),
                "pan" => Move(MoveCamera.Types.Kind.Pan, input),
                "zoom" => Move(MoveCamera.Types.Kind.Zoom, input),
                "home" => Move(MoveCamera.Types.Kind.Home, input),
                "turn" => new() { DragPose = new() { Dx = input.Dx, Dy = input.Dy } },
                _ => null,
            };
            if (command is not null)
                await state.Send(command);
            else if (input.Type == "shown" && ready.CurrentCount == 0)
                ready.Release();
        }
    }

    private static Command Move(MoveCamera.Types.Kind kind, Input input) => new() { Camera = new() { Kind = kind, Dx = input.Dx, Dy = input.Dy } };
}
