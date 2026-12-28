using UniPhys.Compute;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>まとまりごとに細かさを持つ格子の上の移流。</summary>
public sealed class BlockAdvectionTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    public void Dispose() => devices.Dispose();

    /// <summary>回転する流れで塊を4分の1周運ぶ。形に合わせて粗くしても、誤差は一様に細かい格子と変わらず、総量は変わらない。</summary>
    [Fact]
    public void Adapting_to_the_shape_keeps_the_error_and_the_total()
    {
        const int blocks = 8, n = blocks * BlockGrid.Side;
        static double Blob(double x, double z, double cx, double cz) => Math.Exp(-((x / n - cx) * (x / n - cx) + (z / n - cz) * (z / n - cz)) / (0.07 * 0.07));
        (double Error, double Cells, double Total) Run(float tolerance)
        {
            var spin = new BlockAdvection.Spin { X = n / 2f, Z = n / 2f, Rate = 1 };
            using var advection = new BlockAdvection(devices.AcceleratorFor(DeviceRole.Physics), new BlockGrid(blocks, 1, blocks, (_, _, _) => 0), spin, (x, _, z) => Blob(x, z, 0.5, 0.72));
            if (tolerance > 0)
                advection.Adapt(tolerance);
            var steps = (int)Math.Ceiling(Math.PI / 2 / (0.3 / (n * 0.71)));
            var start = advection.Fine().Sum(v => (double)v);
            var cells = 0.0;
            for (var s = 0; s < steps; s++)
            {
                advection.Step((float)(Math.PI / 2 / steps));
                cells += advection.Grid.Cells;
                if (tolerance > 0 && s % 4 == 3)
                    advection.Adapt(tolerance);
            }
            var fine = advection.Fine();
            var (error, norm) = (0.0, 0.0);
            for (var k = 0; k < fine.Length; k++)
            {
                // (x, z) の位置は、90° 回すと (中心 - 高さのずれ, 中心 + 横のずれ) へ移る。
                var exact = Blob(k % n + 0.5, k / (n * BlockGrid.Side) + 0.5, 0.5 - 0.22, 0.5);
                error += (fine[k] - exact) * (fine[k] - exact);
                norm += exact * exact;
            }
            return (Math.Sqrt(error / norm), cells / steps, fine.Sum(v => (double)v) / start - 1);
        }
        var uniform = Run(0);
        var adapted = Run(0.001f);
        Assert.InRange(adapted.Error / uniform.Error, 0, 1.1);
        Assert.InRange(adapted.Cells / uniform.Cells, 0, 0.6);
        Assert.InRange(Math.Abs(adapted.Total), 0, 1e-5);
    }
}
