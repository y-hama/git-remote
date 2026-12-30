using System.Buffers.Binary;
using System.Net.WebSockets;
using System.Text.Json;
using Grpc.Core;
using UniPhys.Contracts;

namespace UniPhys.Frontend.Services;

/// <summary>
/// 描画領域の中継。画像をブラウザへ、マウスの操作をバックエンドへ送る。
/// ブラウザが前の画像を表示し終えるまで次を送らず、その間に届いた画像は最新の1枚にまとめる。
/// </summary>
public static class ViewportSocket
{
    private sealed record Input(string Type, double X, double Y, double Dx, double Dy, long Frame, int Width, int Height, string? Id, double Drive, double Steer, double Brake, double Lift, bool Toggle, bool Menu, double ClientX, double ClientY, double X2, double Y2);

    private static readonly JsonSerializerOptions Json = new(JsonSerializerDefaults.Web);

    public static async Task Handle(HttpContext context, AppState app, WindowLifetime window, IHostApplicationLifetime lifetime)
    {
        if (!context.WebSockets.IsWebSocketRequest || !IsSameOrigin(context))
        {
            context.Response.StatusCode = StatusCodes.Status403Forbidden;
            return;
        }
        using var socket = await context.WebSockets.AcceptWebSocketAsync();
        using var stop = CancellationTokenSource.CreateLinkedTokenSource(context.RequestAborted, lifetime.ApplicationStopping);
        using var sending = new SemaphoreSlim(1);
        using var ready = new SemaphoreSlim(1);
        var frames = SendFrames(socket, app, ready, sending, stop.Token);
        var inputs = ReceiveInputs(socket, app, ready, sending, stop.Token);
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
            // 押したまま画面が閉じても、走り続けないようにする。
            _ = app.Operate(new());
        }
    }

    /// <summary>他のサイトのページから操作されないよう、同じ配信元だけを受け付ける。</summary>
    public static bool IsSameOrigin(HttpContext context) =>
        Uri.TryCreate(context.Request.Headers.Origin, UriKind.Absolute, out var origin) && origin.Authority == context.Request.Host.Value;

    private static async Task SendFrames(WebSocket socket, AppState app, SemaphoreSlim ready, SemaphoreSlim sending, CancellationToken stop)
    {
        using var call = app.Streams.Frames(new(), cancellationToken: stop);
        using var arrived = new SemaphoreSlim(0);
        var gate = new Lock();
        Frame? pending = null;
        var reading = Task.Run(async () =>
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
        }, stop);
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
            await Send(socket, sending, Encode(frame), WebSocketMessageType.Binary, stop);
        }
    }

    /// <summary>[見出しの長さ int32 LE][見出し JSON][画像][カメラの映像…]。映像の長さは見出しにある。</summary>
    private static byte[] Encode(Frame f)
    {
        var header = JsonSerializer.SerializeToUtf8Bytes(new { number = f.Number, width = f.Width, height = f.Height, revision = f.Revision, estimated = f.Estimated, length = f.Image.Length, cameras = f.Cameras.Select(c => new { id = c.Id, name = c.Name, width = c.Width, height = c.Height, length = c.Image.Length }) });
        var bytes = new byte[4 + header.Length + f.Image.Length + f.Cameras.Sum(c => c.Image.Length)];
        BinaryPrimitives.WriteInt32LittleEndian(bytes, header.Length);
        header.CopyTo(bytes, 4);
        var at = 4 + header.Length;
        foreach (var image in f.Cameras.Select(c => c.Image).Prepend(f.Image))
        {
            image.Span.CopyTo(bytes.AsSpan(at));
            at += image.Length;
        }
        return bytes;
    }

    private static async Task ReceiveInputs(WebSocket socket, AppState app, SemaphoreSlim ready, SemaphoreSlim sending, CancellationToken stop)
    {
        var buffer = new byte[4096];
        // 最後に押したのがハンドルの上か。
        var onHandle = false;
        while (true)
        {
            var message = await socket.ReceiveAsync(buffer, stop);
            if (message.MessageType == WebSocketMessageType.Close || !message.EndOfMessage)
                return;
            var input = JsonSerializer.Deserialize<Input>(buffer.AsSpan(0, message.Count), Json)!;
            switch (input.Type)
            {
                case "shown":
                    if (ready.CurrentCount == 0)
                        ready.Release();
                    break;
                case "size":
                    await app.View.SetViewAsync(new() { Width = input.Width, Height = input.Height }, cancellationToken: stop);
                    break;
                case "press":
                    var begin = await app.View.DragGizmoAsync(new() { Phase = GizmoInput.Types.Phase.Begin, Frame = input.Frame, X = input.X, Y = input.Y }, cancellationToken: stop);
                    var grabbed = begin.Status == Contracts.Status.Applied;
                    // つかめない時も、ハンドルの上なら視点は動かさない。
                    onHandle = grabbed || begin.Status == Contracts.Status.ResetRequired;
                    var blocked = begin.Status is Contracts.Status.ResetRequired or Contracts.Status.NotEditable;
                    if (begin.Status == Contracts.Status.ResetRequired)
                        app.Confirm(new(app.L["ResetTitle"], app.L["ResetMessage"], app.L["ResetOnly"], () => app.Control(ControlRequest.Types.Action.Reset)));
                    else if (begin.Status == Contracts.Status.NotEditable)
                        app.Notify(app.L["RunningReadOnly"], true);
                    await Send(socket, sending, JsonSerializer.SerializeToUtf8Bytes(new { press = grabbed ? "gizmo" : blocked ? "none" : "pan" }), WebSocketMessageType.Text, stop);
                    break;
                case "gizmo":
                    var moved = await app.View.DragGizmoAsync(new() { Phase = GizmoInput.Types.Phase.Move, X = input.X, Y = input.Y }, cancellationToken: stop);
                    if (moved.Status == Contracts.Status.Invalid)
                        app.Notify(app.L[moved.Message], true);
                    break;
                case "release":
                    await app.View.DragGizmoAsync(new() { Phase = GizmoInput.Types.Phase.End }, cancellationToken: stop);
                    break;
                case "cancel":
                    await app.View.DragGizmoAsync(new() { Phase = GizmoInput.Types.Phase.Cancel }, cancellationToken: stop);
                    break;
                case "click":
                    var picked = await app.View.PickAsync(new() { Frame = input.Frame, X = (int)input.X, Y = (int)input.Y }, cancellationToken: stop);
                    if (picked.Status == Contracts.Status.Applied)
                        await app.ClickPicked(picked.Node, input.Toggle, input.Menu ? (input.ClientX, input.ClientY) : null, picked.Point);
                    break;
                case "box":
                    var area = await app.View.PickAreaAsync(new() { Frame = input.Frame, X = (int)input.X, Y = (int)input.Y, X2 = (int)input.X2, Y2 = (int)input.Y2 }, cancellationToken: stop);
                    if (area.Status == Contracts.Status.Applied)
                        await app.AddSelected(area.Nodes);
                    break;
                case "orbit" or "pan" or "walk" or "zoom":
                    var kind = input.Type switch { "orbit" => CameraInput.Types.Kind.Orbit, "pan" => CameraInput.Types.Kind.Pan, "walk" => CameraInput.Types.Kind.Walk, _ => CameraInput.Types.Kind.Zoom };
                    var result = await app.View.MoveCameraAsync(new() { Kind = kind, Dx = input.Dx, Dy = input.Dy }, cancellationToken: stop);
                    if (result.Status == Contracts.Status.Ignored)
                        app.Notify(app.L["FreeCameraOnly"], false);
                    break;
                case "home":
                    if (!onHandle)
                        await app.View.MoveCameraAsync(new() { Kind = CameraInput.Types.Kind.Home }, cancellationToken: stop);
                    break;
                case "operate":
                    await app.Operate(new() { Drive = input.Drive, Steer = input.Steer, Brake = input.Brake, Lift = input.Lift });
                    break;
                case "camera":
                    await app.SetView(new() { ActiveCamera = input.Id ?? "" });
                    break;
                case "mode":
                    await app.SetView(new() { Gizmo = (GizmoKind)Math.Clamp((int)input.X, 0, 2) });
                    break;
            }
        }
    }

    /// <summary>WebSocket は同時に2つ送れないため、順番に送る。</summary>
    private static async Task Send(WebSocket socket, SemaphoreSlim sending, byte[] data, WebSocketMessageType type, CancellationToken stop)
    {
        await sending.WaitAsync(stop);
        try
        {
            await socket.SendAsync(data, type, true, stop);
        }
        finally
        {
            sending.Release();
        }
    }
}
