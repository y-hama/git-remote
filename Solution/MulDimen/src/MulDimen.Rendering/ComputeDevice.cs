using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using ILGPU.Runtime.CPU;
using ILGPU.Runtime.Cuda;
using ILGPU.Runtime.OpenCL;

namespace MulDimen.Rendering;

/// <summary>描画に使うデバイス。CUDA、OpenCL、CPU の順に、実際に動いたものを選ぶ。</summary>
public sealed class ComputeDevice : IDisposable
{
    private readonly Context context;

    /// <param name="cpuOnly">GPU を探さない。テストや比較に使う。</param>
    public ComputeDevice(bool cpuOnly = false)
    {
        context = Context.Create(b =>
        {
            b.EnableAlgorithms().Optimize(OptimizationLevel.O2);
            // 既定の CPU デバイスは 16 スレッドの作業グループを模擬し、同期待ちで遅い。最小のグループを使う。
            b.CPU(new CPUDevice(2, 1, Math.Max(1, Environment.ProcessorCount / 2)));
            if (!cpuOnly)
                b.Cuda().OpenCL();
        });
        foreach (var device in context.Devices.OrderBy(Rank).ThenByDescending(d => d.MemorySize))
        {
            Accelerator? opened = null;
            try
            {
                opened = device.CreateAccelerator(context);
                SelfTest(opened);
                Accelerator = opened;
                return;
            }
            catch (Exception) when (device.AcceleratorType != AcceleratorType.CPU)
            {
                // ドライバの不具合などで GPU が使えなくても、次の候補で起動を続ける。
                opened?.Dispose();
            }
        }
        throw new InvalidOperationException("計算に使えるデバイスが無い");
    }

    public Accelerator Accelerator { get; }

    public string Name => Accelerator.AcceleratorType == AcceleratorType.CPU ? "CPU" : $"{Accelerator.Name}（{Accelerator.AcceleratorType}）";

    private static int Rank(Device d) => d.AcceleratorType switch { AcceleratorType.Cuda => 0, AcceleratorType.OpenCL => 1, _ => 2 };

    private static void SelfTest(Accelerator accelerator)
    {
        using var buffer = accelerator.Allocate1D<int>(8);
        accelerator.LoadAutoGroupedStreamKernel<Index1D, ArrayView<int>>(static (i, v) => v[i] = i * 3)(8, buffer.View);
        accelerator.Synchronize();
        if (!buffer.GetAsArray1D().SequenceEqual(Enumerable.Range(0, 8).Select(i => i * 3)))
            throw new InvalidOperationException("動作確認の計算が合わない");
    }

    public void Dispose()
    {
        Accelerator.Dispose();
        context.Dispose();
    }
}
