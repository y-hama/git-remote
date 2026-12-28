using System.Diagnostics;
using ILGPU.Runtime;
using UniPhys.Rendering;

namespace UniPhys.Backend;

/// <summary>
/// 画面を描くレイトレーサと、その専用のアクセラレータ。重いカーネルの読み込みは別のスレッドで行い、描画のスレッドを止めない。
/// アクセラレータを分けるのは、ILGPU が読み込みの間アクセラレータを占有し、同じものを使う描画が待たされるため。
/// </summary>
internal sealed class PreparedTracer
{
    private readonly Task<RayTracer> task;

    /// <param name="accelerator">専用のアクセラレータ。<see cref="Retire"/> で捨てる。</param>
    /// <param name="completed">準備が終わった時に呼ぶ。</param>
    public PreparedTracer(string device, Accelerator accelerator, Func<string, MeshBvh?> meshes, Action completed, ILogger? logger)
    {
        (Device, Accelerator) = (device, accelerator);
        task = Task.Factory.StartNew(() =>
        {
            var time = Stopwatch.StartNew();
            var tracer = new RayTracer(accelerator, meshes);
            logger?.LogInformation("描画の準備（{Device}）: 光線を追うカーネル {Seconds:F1} 秒", device, time.Elapsed.TotalSeconds);
            tracer.PrepareSmoothing();
            logger?.LogInformation("描画の準備（{Device}）が終わりました: {Seconds:F1} 秒", device, time.Elapsed.TotalSeconds);
            return tracer;
        }, CancellationToken.None, TaskCreationOptions.LongRunning, TaskScheduler.Default);
        task.ContinueWith(t =>
        {
            if (t.Exception is { } e)
                logger?.LogError(e, "描画の準備（{Device}）に失敗しました", device);
            completed();
        }, TaskScheduler.Default);
    }

    public string Device { get; }
    public Accelerator Accelerator { get; }
    public bool Preparing => !task.IsCompleted;
    /// <summary>準備が済んだレイトレーサ。準備中か、失敗した時は null。</summary>
    public RayTracer? Tracer => task.IsCompletedSuccessfully ? task.Result : null;
    public string? Failure => task.Exception?.GetBaseException().Message;

    public void Wait(TimeSpan most) => Task.WaitAny([task], most);

    /// <summary>使い終える。準備の途中なら、終わってから捨てるので、呼んだ側は待たない。</summary>
    public void Retire() => task.ContinueWith(t =>
    {
        if (t.IsCompletedSuccessfully)
            t.Result.Dispose();
        Accelerator.Dispose();
    }, CancellationToken.None, TaskContinuationOptions.ExecuteSynchronously, TaskScheduler.Default);
}
