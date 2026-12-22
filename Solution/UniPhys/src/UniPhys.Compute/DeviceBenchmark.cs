using System.Diagnostics;
using ILGPU;
using ILGPU.Runtime;

namespace UniPhys.Compute;

public enum PerformanceTier { Cpu, Low, Reference, High }

/// <param name="Fp64Gflops">FP64 を使えないデバイスでは 0。</param>
public sealed record BenchmarkResult(double Fp32Gflops, double Fp64Gflops, double BandwidthGBps);

/// <summary>性能ティアを決めるための短い計測。</summary>
public static class DeviceBenchmark
{
    private const int Iterations = 256;

    public static BenchmarkResult Run(Accelerator accelerator, int items = 1 << 20)
    {
        double fp32, fp64 = 0, bandwidth;
        using (var a = accelerator.Allocate1D<float>(items))
        using (var b = accelerator.Allocate1D<float>(items))
        {
            var kernel = accelerator.LoadAutoGroupedStreamKernel<Index1D, ArrayView<float>>(Fp32Kernel);
            fp32 = 2.0 * Iterations * items / Best(accelerator, () => kernel(items, a.View)) / 1e9;
            var copy = accelerator.LoadAutoGroupedStreamKernel<Index1D, ArrayView<float>, ArrayView<float>>(CopyKernel);
            bandwidth = 2.0 * sizeof(float) * items / Best(accelerator, () => copy(items, a.View, b.View)) / 1e9;
        }
        try
        {
            using var c = accelerator.Allocate1D<double>(items);
            var kernel = accelerator.LoadAutoGroupedStreamKernel<Index1D, ArrayView<double>>(Fp64Kernel);
            fp64 = 2.0 * Iterations * items / Best(accelerator, () => kernel(items, c.View)) / 1e9;
        }
        catch (Exception e) when (e is NotSupportedException or CapabilityNotSupportedException)
        {
        }
        return new(fp32, fp64, bandwidth);
    }

    /// <summary>暫定の境界値。実機の計測（M0-T20）の後に見直す。</summary>
    public static PerformanceTier Classify(DeviceInfo device, BenchmarkResult result)
    {
        if (device.Kind == DeviceKind.Cpu)
            return PerformanceTier.Cpu;
        var memory = device.MemoryBytes / 1e9;
        if (memory < 7.5 || result.Fp32Gflops < 5_000)
            return PerformanceTier.Low;
        return memory < 14 || result.Fp32Gflops < 25_000 ? PerformanceTier.Reference : PerformanceTier.High;
    }

    private static double Best(Accelerator accelerator, Action action)
    {
        action();
        accelerator.Synchronize();
        var best = double.MaxValue;
        for (var i = 0; i < 3; i++)
        {
            var start = Stopwatch.GetTimestamp();
            action();
            accelerator.Synchronize();
            best = Math.Min(best, Stopwatch.GetElapsedTime(start).TotalSeconds);
        }
        return best;
    }

    private static void Fp32Kernel(Index1D i, ArrayView<float> v)
    {
        var x = i.X * 1e-6f;
        for (var k = 0; k < Iterations; k++)
            x = x * 0.999f + 0.001f;
        v[i] = x;
    }

    private static void Fp64Kernel(Index1D i, ArrayView<double> v)
    {
        var x = i.X * 1e-6;
        for (var k = 0; k < Iterations; k++)
            x = x * 0.999 + 0.001;
        v[i] = x;
    }

    private static void CopyKernel(Index1D i, ArrayView<float> from, ArrayView<float> to) => to[i] = from[i];
}
