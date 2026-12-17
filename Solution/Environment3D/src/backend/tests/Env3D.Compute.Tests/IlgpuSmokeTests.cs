using ILGPU;
using ILGPU.Runtime;
using ILGPU.Runtime.CPU;

namespace Env3D.Compute.Tests;

// ILGPU が .NET 10 で動くことの確認 (S01-T01)
public class IlgpuSmokeTests
{
    private static void AddKernel(Index1D i, ArrayView<double> a, ArrayView<double> b, ArrayView<double> c)
        => c[i] = a[i] + b[i];

    [Fact]
    public void CpuAccelerator_RunsDoubleKernel()
    {
        using var context = Context.Create(builder => builder.CPU());
        using var accel = context.CreateCPUAccelerator(0);
        var kernel = accel.LoadAutoGroupedStreamKernel<Index1D, ArrayView<double>, ArrayView<double>, ArrayView<double>>(AddKernel);
        const int n = 1000;
        var a = Enumerable.Range(0, n).Select(x => (double)x).ToArray();
        var b = Enumerable.Range(0, n).Select(x => 0.5 * x).ToArray();
        using var da = accel.Allocate1D(a);
        using var db = accel.Allocate1D(b);
        using var dc = accel.Allocate1D<double>(n);
        kernel(n, da.View, db.View, dc.View);
        accel.Synchronize();
        var c = dc.GetAsArray1D();
        for (int i = 0; i < n; i++) Assert.Equal(1.5 * i, c[i]);
    }
}
