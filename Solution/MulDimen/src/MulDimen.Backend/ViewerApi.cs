using Grpc.Core;
using MulDimen.Contracts;

namespace MulDimen.Backend;

public sealed class ViewerApi(Engine engine, IHostApplicationLifetime lifetime) : Viewer.ViewerBase
{
    public override Task<Reply> Apply(Command request, ServerCallContext context) => Task.FromResult(engine.Apply(request));

    public override Task Frames(FramesRequest request, IServerStreamWriter<Frame> responseStream, ServerCallContext context) =>
        Send(engine.Frames, responseStream, context);

    public override Task Watch(WatchRequest request, IServerStreamWriter<State> responseStream, ServerCallContext context) =>
        Send(engine.States, responseStream, context);

    private async Task Send<T>(Latest<T> source, IServerStreamWriter<T> stream, ServerCallContext context) where T : class
    {
        using var stop = CancellationTokenSource.CreateLinkedTokenSource(context.CancellationToken, lifetime.ApplicationStopping);
        try
        {
            await foreach (var value in source.Read(stop.Token))
                await stream.WriteAsync(value, stop.Token);
        }
        catch (OperationCanceledException) when (stop.IsCancellationRequested)
        {
            // 相手が閉じたか、アプリが終わる。
        }
    }
}
