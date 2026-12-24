using System.Collections.Concurrent;
using ILGPU;
using ILGPU.Runtime;

namespace UniPhys.Learning;

/// <summary>
/// 1つの番号ごとに独立したカーネルを、デバイスに合う方法で動かす。GPU では ILGPU に任せる。
/// CPU では、スレッドで分けて同じ関数を直接呼ぶ。学習は短いカーネルを何度も呼ぶので、ILGPU の CPU 用の準備の時間の方が長くなるため。
/// </summary>
/// <param name="kernel">CPU でも、GPU と同じカーネルとして動かす。遅いので、確認だけに使う。</param>
public sealed class Launcher(Accelerator accelerator, bool kernel)
{
    /// <summary>これより少ない番号は、スレッドに分けない。</summary>
    private const int small = 4096;

    private static void Run(int count, Action<Index1D> kernel)
    {
        if (count < small)
        {
            for (var i = 0; i < count; i++)
                kernel(i);
            return;
        }
        Parallel.ForEach(Partitioner.Create(0, count, Math.Max(small / 4, count / (4 * Environment.ProcessorCount))), range =>
        {
            for (var i = range.Item1; i < range.Item2; i++)
                kernel(i);
        });
    }

    /// <summary>カーネルを C# の関数として直接呼ぶか。</summary>
    public bool Direct { get; } = accelerator.AcceleratorType == AcceleratorType.CPU && !kernel;

    public Action<Index1D, T1> Load<T1>(Action<Index1D, T1> body) where T1 : struct =>
        Direct ? (count, a) => Run(count, at => body(at, a)) : accelerator.LoadAutoGroupedStreamKernel(body);

    public Action<Index1D, T1, T2> Load<T1, T2>(Action<Index1D, T1, T2> body) where T1 : struct where T2 : struct =>
        Direct ? (count, a, b) => Run(count, at => body(at, a, b)) : accelerator.LoadAutoGroupedStreamKernel(body);

    public Action<Index1D, T1, T2, T3> Load<T1, T2, T3>(Action<Index1D, T1, T2, T3> body) where T1 : struct where T2 : struct where T3 : struct =>
        Direct ? (count, a, b, c) => Run(count, at => body(at, a, b, c)) : accelerator.LoadAutoGroupedStreamKernel(body);

    public Action<Index1D, T1, T2, T3, T4> Load<T1, T2, T3, T4>(Action<Index1D, T1, T2, T3, T4> body) where T1 : struct where T2 : struct where T3 : struct where T4 : struct =>
        Direct ? (count, a, b, c, d) => Run(count, at => body(at, a, b, c, d)) : accelerator.LoadAutoGroupedStreamKernel(body);

    public Action<Index1D, T1, T2, T3, T4, T5> Load<T1, T2, T3, T4, T5>(Action<Index1D, T1, T2, T3, T4, T5> body) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct =>
        Direct ? (count, a, b, c, d, e) => Run(count, at => body(at, a, b, c, d, e)) : accelerator.LoadAutoGroupedStreamKernel(body);

    public Action<Index1D, T1, T2, T3, T4, T5, T6> Load<T1, T2, T3, T4, T5, T6>(Action<Index1D, T1, T2, T3, T4, T5, T6> body) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct =>
        Direct ? (count, a, b, c, d, e, f) => Run(count, at => body(at, a, b, c, d, e, f)) : accelerator.LoadAutoGroupedStreamKernel(body);

    public Action<Index1D, T1, T2, T3, T4, T5, T6, T7> Load<T1, T2, T3, T4, T5, T6, T7>(Action<Index1D, T1, T2, T3, T4, T5, T6, T7> body) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct =>
        Direct ? (count, a, b, c, d, e, f, g) => Run(count, at => body(at, a, b, c, d, e, f, g)) : accelerator.LoadAutoGroupedStreamKernel(body);

    public Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8> Load<T1, T2, T3, T4, T5, T6, T7, T8>(Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8> body) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct =>
        Direct ? (count, a, b, c, d, e, f, g, h) => Run(count, at => body(at, a, b, c, d, e, f, g, h)) : accelerator.LoadAutoGroupedStreamKernel(body);

    public Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9> Load<T1, T2, T3, T4, T5, T6, T7, T8, T9>(Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9> body) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct where T9 : struct =>
        Direct ? (count, a, b, c, d, e, f, g, h, i) => Run(count, at => body(at, a, b, c, d, e, f, g, h, i)) : accelerator.LoadAutoGroupedStreamKernel(body);

    public Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10> Load<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10>(Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10> body) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct where T9 : struct where T10 : struct =>
        Direct ? (count, a, b, c, d, e, f, g, h, i, j) => Run(count, at => body(at, a, b, c, d, e, f, g, h, i, j)) : accelerator.LoadAutoGroupedStreamKernel(body);

    public Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11> Load<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11>(Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11> body) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct where T9 : struct where T10 : struct where T11 : struct =>
        Direct ? (count, a, b, c, d, e, f, g, h, i, j, k) => Run(count, at => body(at, a, b, c, d, e, f, g, h, i, j, k)) : accelerator.LoadAutoGroupedStreamKernel(body);
}
