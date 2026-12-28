using UniPhys.Compute;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>まとまりごとに細かさを持つ格子の上の、非圧縮の流れ。</summary>
public sealed class BlockFlowTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    public void Dispose() => devices.Dispose();

    /// <summary>壁に囲まれた箱の中の、粘性の無いテイラーの渦は定常。運んでも形が崩れない。</summary>
    [Fact]
    public void A_steady_vortex_stays_as_it_is()
    {
        const int blocks = 4, n = blocks * BlockGrid.Side;
        static (double U, double W) Exact(double x, double z) => (Math.Sin(Math.PI * x) * Math.Cos(Math.PI * z), -Math.Cos(Math.PI * x) * Math.Sin(Math.PI * z));
        using var flow = new BlockFlow(devices.AcceleratorFor(DeviceRole.Physics), new BlockGrid(blocks, 1, blocks, (_, _, _) => 0), (x, _, z) => { var v = Exact(x / n, z / n); return (v.U * n, 0, v.W * n); });
        for (var s = 0; s < 4; s++)
            flow.Step(0.4f / n);
        var (u, w) = (flow.Fine(0), flow.Fine(2));
        var (error, norm) = (0.0, 0.0);
        for (var z = 0; z < n; z++)
            for (var x = 0; x < n; x++)
            {
                var (a, b) = Exact((x + 0.5) / n, (z + 0.5) / n);
                var i = (z * BlockGrid.Side + 4) * n + x;
                error += Math.Pow(u[i] / n - a, 2) + Math.Pow(w[i] / n - b, 2);
                norm += a * a + b * b;
            }
        Assert.InRange(Math.Sqrt(error / norm), 0, 1e-3);
    }
}
