using System.Collections.Concurrent;
using System.Runtime.CompilerServices;
using System.Runtime.ExceptionServices;
using ILGPU;
using ILGPU.Runtime;

namespace UniPhys.Compute;

/// <summary>
/// カーネルを読み込む、ただ1つの入口。GPU では ILGPU がそのまま実行する。
/// CPU では、ILGPU の CPU アクセラレータを通さず、カーネル専用のスレッドが、空いた順に次の呼び出しを受け持つ。
/// ILGPU は呼び出しをスレッドへ先に割り振り、2つずつ待ち合うので、手間が場所で違うと（空の格子と物のある格子、空と物のある画素）コアが遊ぶ。
/// 実行するのは同じメソッドなので、結果は同じになる。作業グループの中で待ち合うカーネル（Group、LocalMemory）には使えない。
/// 呼び出しの数が 0 の時は何もしない。CPU では何も起きないが、CUDA は起動そのものを invalid argument で断る。
/// </summary>
public static class Kernels
{
    public static Action<Index1D, T1> LoadKernel<T1>(this Accelerator accelerator, Action<Index1D, T1> kernel) where T1 : struct
    {
        Action<Index1D, T1> run = KernelLoads.Time<Action<Index1D, T1>>(Name(kernel), () => accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1) => Run(index.X, i => kernel(i, a1))
            : accelerator.LoadStable<T1>(kernel));
        var name = Name(kernel);
        var (block, bytes) = Shape(kernel);
        return (index, a1) =>
        {
            if (index.X <= 0)
                return;
            WorkMeter.Current?.Add(name, (double)index.X * Items(block, a1), bytes);
            if (KernelProbe.Current is not { } probe)
                run(index, a1);
            else
            {
                var start = KernelProbe.Begin(accelerator);
                run(index, a1);
                probe.End(name, accelerator, start);
            }
        };
    }
    public static Action<Index1D, T1, T2> LoadKernel<T1, T2>(this Accelerator accelerator, Action<Index1D, T1, T2> kernel) where T1 : struct where T2 : struct
    {
        Action<Index1D, T1, T2> run = KernelLoads.Time<Action<Index1D, T1, T2>>(Name(kernel), () => accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2) => Run(index.X, i => kernel(i, a1, a2))
            : accelerator.LoadStable<T1, T2>(kernel));
        var name = Name(kernel);
        var (block, bytes) = Shape(kernel);
        return (index, a1, a2) =>
        {
            if (index.X <= 0)
                return;
            WorkMeter.Current?.Add(name, (double)index.X * Items(block, a1), bytes);
            if (KernelProbe.Current is not { } probe)
                run(index, a1, a2);
            else
            {
                var start = KernelProbe.Begin(accelerator);
                run(index, a1, a2);
                probe.End(name, accelerator, start);
            }
        };
    }
    public static Action<Index1D, T1, T2, T3> LoadKernel<T1, T2, T3>(this Accelerator accelerator, Action<Index1D, T1, T2, T3> kernel) where T1 : struct where T2 : struct where T3 : struct
    {
        Action<Index1D, T1, T2, T3> run = KernelLoads.Time<Action<Index1D, T1, T2, T3>>(Name(kernel), () => accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3) => Run(index.X, i => kernel(i, a1, a2, a3))
            : accelerator.LoadStable<T1, T2, T3>(kernel));
        var name = Name(kernel);
        var (block, bytes) = Shape(kernel);
        return (index, a1, a2, a3) =>
        {
            if (index.X <= 0)
                return;
            WorkMeter.Current?.Add(name, (double)index.X * Items(block, a1), bytes);
            if (KernelProbe.Current is not { } probe)
                run(index, a1, a2, a3);
            else
            {
                var start = KernelProbe.Begin(accelerator);
                run(index, a1, a2, a3);
                probe.End(name, accelerator, start);
            }
        };
    }
    public static Action<Index1D, T1, T2, T3, T4> LoadKernel<T1, T2, T3, T4>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct
    {
        Action<Index1D, T1, T2, T3, T4> run = KernelLoads.Time<Action<Index1D, T1, T2, T3, T4>>(Name(kernel), () => accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4) => Run(index.X, i => kernel(i, a1, a2, a3, a4))
            : accelerator.LoadStable<T1, T2, T3, T4>(kernel));
        var name = Name(kernel);
        var (block, bytes) = Shape(kernel);
        return (index, a1, a2, a3, a4) =>
        {
            if (index.X <= 0)
                return;
            WorkMeter.Current?.Add(name, (double)index.X * Items(block, a1), bytes);
            if (KernelProbe.Current is not { } probe)
                run(index, a1, a2, a3, a4);
            else
            {
                var start = KernelProbe.Begin(accelerator);
                run(index, a1, a2, a3, a4);
                probe.End(name, accelerator, start);
            }
        };
    }
    public static Action<Index1D, T1, T2, T3, T4, T5> LoadKernel<T1, T2, T3, T4, T5>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct
    {
        Action<Index1D, T1, T2, T3, T4, T5> run = KernelLoads.Time<Action<Index1D, T1, T2, T3, T4, T5>>(Name(kernel), () => accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4, a5) => Run(index.X, i => kernel(i, a1, a2, a3, a4, a5))
            : accelerator.LoadStable<T1, T2, T3, T4, T5>(kernel));
        var name = Name(kernel);
        var (block, bytes) = Shape(kernel);
        return (index, a1, a2, a3, a4, a5) =>
        {
            if (index.X <= 0)
                return;
            WorkMeter.Current?.Add(name, (double)index.X * Items(block, a1), bytes);
            if (KernelProbe.Current is not { } probe)
                run(index, a1, a2, a3, a4, a5);
            else
            {
                var start = KernelProbe.Begin(accelerator);
                run(index, a1, a2, a3, a4, a5);
                probe.End(name, accelerator, start);
            }
        };
    }
    public static Action<Index1D, T1, T2, T3, T4, T5, T6> LoadKernel<T1, T2, T3, T4, T5, T6>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct
    {
        Action<Index1D, T1, T2, T3, T4, T5, T6> run = KernelLoads.Time<Action<Index1D, T1, T2, T3, T4, T5, T6>>(Name(kernel), () => accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4, a5, a6) => Run(index.X, i => kernel(i, a1, a2, a3, a4, a5, a6))
            : accelerator.LoadStable<T1, T2, T3, T4, T5, T6>(kernel));
        var name = Name(kernel);
        var (block, bytes) = Shape(kernel);
        return (index, a1, a2, a3, a4, a5, a6) =>
        {
            if (index.X <= 0)
                return;
            WorkMeter.Current?.Add(name, (double)index.X * Items(block, a1), bytes);
            if (KernelProbe.Current is not { } probe)
                run(index, a1, a2, a3, a4, a5, a6);
            else
            {
                var start = KernelProbe.Begin(accelerator);
                run(index, a1, a2, a3, a4, a5, a6);
                probe.End(name, accelerator, start);
            }
        };
    }
    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7> LoadKernel<T1, T2, T3, T4, T5, T6, T7>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct
    {
        Action<Index1D, T1, T2, T3, T4, T5, T6, T7> run = KernelLoads.Time<Action<Index1D, T1, T2, T3, T4, T5, T6, T7>>(Name(kernel), () => accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4, a5, a6, a7) => Run(index.X, i => kernel(i, a1, a2, a3, a4, a5, a6, a7))
            : accelerator.LoadStable<T1, T2, T3, T4, T5, T6, T7>(kernel));
        var name = Name(kernel);
        var (block, bytes) = Shape(kernel);
        return (index, a1, a2, a3, a4, a5, a6, a7) =>
        {
            if (index.X <= 0)
                return;
            WorkMeter.Current?.Add(name, (double)index.X * Items(block, a1), bytes);
            if (KernelProbe.Current is not { } probe)
                run(index, a1, a2, a3, a4, a5, a6, a7);
            else
            {
                var start = KernelProbe.Begin(accelerator);
                run(index, a1, a2, a3, a4, a5, a6, a7);
                probe.End(name, accelerator, start);
            }
        };
    }
    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8> LoadKernel<T1, T2, T3, T4, T5, T6, T7, T8>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct
    {
        Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8> run = KernelLoads.Time<Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8>>(Name(kernel), () => accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4, a5, a6, a7, a8) => Run(index.X, i => kernel(i, a1, a2, a3, a4, a5, a6, a7, a8))
            : accelerator.LoadStable<T1, T2, T3, T4, T5, T6, T7, T8>(kernel));
        var name = Name(kernel);
        var (block, bytes) = Shape(kernel);
        return (index, a1, a2, a3, a4, a5, a6, a7, a8) =>
        {
            if (index.X <= 0)
                return;
            WorkMeter.Current?.Add(name, (double)index.X * Items(block, a1), bytes);
            if (KernelProbe.Current is not { } probe)
                run(index, a1, a2, a3, a4, a5, a6, a7, a8);
            else
            {
                var start = KernelProbe.Begin(accelerator);
                run(index, a1, a2, a3, a4, a5, a6, a7, a8);
                probe.End(name, accelerator, start);
            }
        };
    }
    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9> LoadKernel<T1, T2, T3, T4, T5, T6, T7, T8, T9>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct where T9 : struct
    {
        Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9> run = KernelLoads.Time<Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9>>(Name(kernel), () => accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4, a5, a6, a7, a8, a9) => Run(index.X, i => kernel(i, a1, a2, a3, a4, a5, a6, a7, a8, a9))
            : accelerator.LoadStable<T1, T2, T3, T4, T5, T6, T7, T8, T9>(kernel));
        var name = Name(kernel);
        var (block, bytes) = Shape(kernel);
        return (index, a1, a2, a3, a4, a5, a6, a7, a8, a9) =>
        {
            if (index.X <= 0)
                return;
            WorkMeter.Current?.Add(name, (double)index.X * Items(block, a1), bytes);
            if (KernelProbe.Current is not { } probe)
                run(index, a1, a2, a3, a4, a5, a6, a7, a8, a9);
            else
            {
                var start = KernelProbe.Begin(accelerator);
                run(index, a1, a2, a3, a4, a5, a6, a7, a8, a9);
                probe.End(name, accelerator, start);
            }
        };
    }
    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10> LoadKernel<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct where T9 : struct where T10 : struct
    {
        Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10> run = KernelLoads.Time<Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10>>(Name(kernel), () => accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10) => Run(index.X, i => kernel(i, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10))
            : accelerator.LoadStable<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10>(kernel));
        var name = Name(kernel);
        var (block, bytes) = Shape(kernel);
        return (index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10) =>
        {
            if (index.X <= 0)
                return;
            WorkMeter.Current?.Add(name, (double)index.X * Items(block, a1), bytes);
            if (KernelProbe.Current is not { } probe)
                run(index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10);
            else
            {
                var start = KernelProbe.Begin(accelerator);
                run(index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10);
                probe.End(name, accelerator, start);
            }
        };
    }
    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11> LoadKernel<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct where T9 : struct where T10 : struct where T11 : struct
    {
        Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11> run = KernelLoads.Time<Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11>>(Name(kernel), () => accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11) => Run(index.X, i => kernel(i, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11))
            : accelerator.LoadStable<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11>(kernel));
        var name = Name(kernel);
        var (block, bytes) = Shape(kernel);
        return (index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11) =>
        {
            if (index.X <= 0)
                return;
            WorkMeter.Current?.Add(name, (double)index.X * Items(block, a1), bytes);
            if (KernelProbe.Current is not { } probe)
                run(index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11);
            else
            {
                var start = KernelProbe.Begin(accelerator);
                run(index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11);
                probe.End(name, accelerator, start);
            }
        };
    }
    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12> LoadKernel<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct where T9 : struct where T10 : struct where T11 : struct where T12 : struct
    {
        Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12> run = KernelLoads.Time<Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12>>(Name(kernel), () => accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12) => Run(index.X, i => kernel(i, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12))
            : accelerator.LoadStable<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12>(kernel));
        var name = Name(kernel);
        var (block, bytes) = Shape(kernel);
        return (index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12) =>
        {
            if (index.X <= 0)
                return;
            WorkMeter.Current?.Add(name, (double)index.X * Items(block, a1), bytes);
            if (KernelProbe.Current is not { } probe)
                run(index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12);
            else
            {
                var start = KernelProbe.Begin(accelerator);
                run(index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12);
                probe.End(name, accelerator, start);
            }
        };
    }
    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13> LoadKernel<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct where T9 : struct where T10 : struct where T11 : struct where T12 : struct where T13 : struct
    {
        Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13> run = KernelLoads.Time<Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13>>(Name(kernel), () => accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13) => Run(index.X, i => kernel(i, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13))
            : accelerator.LoadStable<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13>(kernel));
        var name = Name(kernel);
        var (block, bytes) = Shape(kernel);
        return (index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13) =>
        {
            if (index.X <= 0)
                return;
            WorkMeter.Current?.Add(name, (double)index.X * Items(block, a1), bytes);
            if (KernelProbe.Current is not { } probe)
                run(index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13);
            else
            {
                var start = KernelProbe.Begin(accelerator);
                run(index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13);
                probe.End(name, accelerator, start);
            }
        };
    }
    public static Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13, T14> LoadKernel<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13, T14>(this Accelerator accelerator, Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13, T14> kernel) where T1 : struct where T2 : struct where T3 : struct where T4 : struct where T5 : struct where T6 : struct where T7 : struct where T8 : struct where T9 : struct where T10 : struct where T11 : struct where T12 : struct where T13 : struct where T14 : struct
    {
        Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13, T14> run = KernelLoads.Time<Action<Index1D, T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13, T14>>(Name(kernel), () => accelerator.AcceleratorType == AcceleratorType.CPU
            ? (index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13, a14) => Run(index.X, i => kernel(i, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13, a14))
            : accelerator.LoadStable<T1, T2, T3, T4, T5, T6, T7, T8, T9, T10, T11, T12, T13, T14>(kernel));
        var name = Name(kernel);
        var (block, bytes) = Shape(kernel);
        return (index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13, a14) =>
        {
            if (index.X <= 0)
                return;
            WorkMeter.Current?.Add(name, (double)index.X * Items(block, a1), bytes);
            if (KernelProbe.Current is not { } probe)
                run(index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13, a14);
            else
            {
                var start = KernelProbe.Begin(accelerator);
                run(index, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, a12, a13, a14);
                probe.End(name, accelerator, start);
            }
        };
    }

    /// <summary>区画を受け持つカーネルか（名前が Block で終わる）と、要素1つで読み書きする配列の大きさの合計。</summary>
    private static (bool Block, double Bytes) Shape(Delegate kernel) => (kernel.Method.Name.EndsWith("Block", StringComparison.Ordinal),
        kernel.Method.GetParameters().Select(p => p.ParameterType)
            .Where(t => t.IsGenericType && t.GetGenericTypeDefinition() == typeof(ArrayView<>))
            .Sum(t => (int)typeof(Unsafe).GetMethod(nameof(Unsafe.SizeOf))!.MakeGenericMethod(t.GetGenericArguments()[0]).Invoke(null, null)!));

    private static int Items<T>(bool block, T first) => !block ? 1 : first switch { int size => size, IPerThread span => span.Items, _ => 1 };

    private static string Name(Delegate kernel) => $"{kernel.Method.DeclaringType?.Name.Split('`')[0]}.{kernel.Method.Name}";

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
