using ILGPU;
using ILGPU.Runtime;
using ILGPU.Runtime.CPU;

namespace UniPhys.Compute.Tests;

public class CpuAcceleratorTests
{
    [Fact]
    public void Kernel_runs_on_cpu()
    {
        using var context = Context.Create(b => b.CPU());
        using var accelerator = context.CreateCPUAccelerator(0);
        using var buffer = accelerator.Allocate1D<double>(1000);
        var kernel = accelerator.LoadAutoGroupedStreamKernel<Index1D, ArrayView<double>>(Square);
        kernel(1000, buffer.View);
        accelerator.Synchronize();
        Assert.Equal(Enumerable.Range(0, 1000).Select(i => (double)i * i), buffer.GetAsArray1D());
    }

    private static void Square(Index1D i, ArrayView<double> v) => v[i] = (double)i.X * i.X;
}
