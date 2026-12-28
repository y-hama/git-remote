using System.Collections.Concurrent;
using System.Runtime.ExceptionServices;
using ILGPU;
using ILGPU.Runtime;

namespace UniPhys.Compute;

/// <summary>
/// カーネルを読み込む、ただ1つの入口。GPU では ILGPU がそのまま実行する。
/// CPU では、ILGPU の CPU アクセラレータを通さず、カーネル専用のスレッドが、空いた順に次の呼び出しを受け持つ。
/// ILGPU は呼び出しをスレッドへ先に割り振り、2つずつ待ち合うので、手間が場所で違うと（空の格子と物のある格子、空と物のある画素）コアが遊ぶ。
/// 実行するのは同じメソッドなので、結果は同じになる。作業グループの中で待ち合うカーネル（Group、LocalMemory）には使えない。
/// </summary>
public static class Kernels
{
    public static Action<Index1D, T1> LoadKernel<T1>(this Accelerator accelerator, Action<Index1D, T1> kernel) where T1 : struct =>
        accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1) => Run(index.X, i => kernel(i, a1))
            : accelerator.LoadAutoGroupedStreamKernel<Index1D, T1>(kernel);
    public static Action<Index1D, T1, T2> LoadKernel<T1, T2>(this Accelerator accelerator, Action<Index1D, T1, T2> kernel) where T1 : struct where T2 : struct =>
        accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2) => Run(index.X, i => kernel(i, a1, a2))
            : accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2>(kernel);
    public static Action<Index1D, T1, T2, T3> LoadKernel<T1, T2, T3>(this Accelerator accelerator, Action<Index1D, T1, T2, T3> kernel) where T1 : struct where T2 : struct where T3 : struct =>
        accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3) => Run(index.X, i => kernel(i, a1, a2, a3))
            : accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3>(kernel);
    public static Action<Index1D, T1, T2, T3, T4> LoadKernel<T1, T2, T3, T4>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct =>
        accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4) => Run(index.X, i => kernel(i, a1, a2, a3, a4))
            : accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4>(kernel);
    public static Action<Index1D, T1, T2, T3, T4, T5> LoadKernel<T1, T2, T3, T4, T5>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct =>
        accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4, a5) => Run(index.X, i => kernel(i, a1, a2, a3, a4, a5))
            : accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4, T5>(kernel);
    public static Action<Index1D, T1, T2, T3, T4, T5, T6> LoadKernel<T1, T2, T3, T4, T5, T6>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct =>
        accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4, a5, a6) => Run(index.X, i => kernel(i, a1, a2, a3, a4, a5, a6))
            : accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4, T5, T6>(kernel);
    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7> LoadKernel<T1, T2, T3, T4, T5, T6, T7>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct =>
        accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4, a5, a6, a7) => Run(index.X, i => kernel(i, a1, a2, a3, a4, a5, a6, a7))
            : accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4, T5, T6, T7>(kernel);
    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8> LoadKernel<T1, T2, T3, T4, T5, T6, T7, T8>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct =>
        accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4, a5, a6, a7, a8) => Run(index.X, i => kernel(i, a1, a2, a3, a4, a5, a6, a7, a8))
            : accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4, T5, T6, T7, T8>(kernel);
    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9> LoadKernel<T1, T2, T3, T4, T5, T6, T7, T8, T9>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct where T9 : struct =>
        accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4, a5, a6, a7, a8, a9) => Run(index.X, i => kernel(i, a1, a2, a3, a4, a5, a6, a7, a8, a9))
            : accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9>(kernel);
    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10> LoadKernel<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct where T9 : struct where T10 : struct =>
        accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10) => Run(index.X, i => kernel(i, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10))
            : accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10>(kernel);
    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11> LoadKernel<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct where T9 : struct where T10 : struct where T11 : struct =>
        accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11) => Run(index.X, i => kernel(i, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11))
            : accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11>(kernel);
    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12> LoadKernel<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct where T9 : struct where T10 : struct where T11 : struct where T12 : struct =>
        accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12) => Run(index.X, i => kernel(i, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12))
            : accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12>(kernel);
    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13> LoadKernel<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct where T9 : struct where T10 : struct where T11 : struct where T12 : struct where T13 : struct =>
        accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13) => Run(index.X, i => kernel(i, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13))
            : accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13>(kernel);
    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13, T14> LoadKernel<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13, T14>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13, T14> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct where T9 : struct where T10 : struct where T11 : struct where T12 : struct where T13 : struct where T14 : struct =>
        accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13, a14) => Run(index.X, i => kernel(i, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13, a14))
            : accelerator.LoadAutoGroupedStreamKernel<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13, T14>(kernel);
    /// <summary>
    /// カーネル専用のスレッドで分ける。.NET の共有スレッドプールを使うと、計算が続く間、サーバが画面からの操作に応えるスレッドが足りなくなる。
    /// </summary>
    private static readonly ParallelOptions Own = new() { TaskScheduler = new Workers(Math.Max(1, Environment.ProcessorCount - 1)) };

    private static void Run(int count, Action<int> body)
    {
        try
        {
            Parallel.For(0, count, Own, body);
        }
        catch (AggregateException e)
        {
            // ILGPU で実行した時と同じように、カーネルの例外をそのまま伝える。
            ExceptionDispatchInfo.Capture(e.InnerExceptions[0]).Throw();
        }
    }

    /// <summary>決まった数のスレッドで、積まれた順に実行する。呼んだスレッドも自分の分を実行するので、空きが無くても止まらない。</summary>
    private sealed class Workers : TaskScheduler
    {
        private readonly BlockingCollection<Task> queue = new();

        public Workers(int count)
        {
            for (var i = 0; i < count; i++)
                new Thread(() =>
                {
                    foreach (var task in queue.GetConsumingEnumerable())
                        TryExecuteTask(task);
                }) { IsBackground = true, Name = $"Kernel {i}" }.Start();
        }

        protected override void QueueTask(Task task) => queue.Add(task);

        protected override bool TryExecuteTaskInline(Task task, bool taskWasPreviouslyQueued) => !taskWasPreviouslyQueued && TryExecuteTask(task);

        protected override IEnumerable<Task> GetScheduledTasks() => queue.ToArray();
    }
}
