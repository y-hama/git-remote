using Grpc.Core;
using MulDimen.Contracts;

namespace MulDimen.Frontend.Services;

/// <summary>バックエンドの今の状態を受け取り続け、画面の操作を送る。判断はすべてバックエンドが行う。</summary>
public sealed class ViewerState(Viewer.ViewerClient viewer, ILogger<ViewerState> logger) : BackgroundService
{
    public State? State { get; private set; }
    /// <summary>画面に出す知らせ。無ければ null。</summary>
    public string? Problem { get; private set; }

    public event Action? Changed;

    public async Task Send(Command command)
    {
        string? problem;
        try
        {
            var reply = await viewer.ApplyAsync(command);
            problem = reply.Applied ? null : reply.Message;
        }
        catch (RpcException e)
        {
            logger.LogWarning(e, "操作を送れない");
            problem = "計算のプロセスにつながりません。";
        }
        if (problem == Problem)
            return;
        Problem = problem;
        Changed?.Invoke();
    }

    protected override async Task ExecuteAsync(CancellationToken stop)
    {
        while (!stop.IsCancellationRequested)
        {
            try
            {
                using var call = viewer.Watch(new(), cancellationToken: stop);
                await foreach (var state in call.ResponseStream.ReadAllAsync(stop))
                {
                    State = state;
                    Changed?.Invoke();
                }
            }
            catch (Exception e) when (e is RpcException or OperationCanceledException)
            {
                if (stop.IsCancellationRequested)
                    return;
                logger.LogWarning("バックエンドとの通信が切れた。つなぎ直す");
            }
            await Task.Delay(500, stop).ConfigureAwait(ConfigureAwaitOptions.SuppressThrowing);
        }
    }
}
