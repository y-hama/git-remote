using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>GPR の弾性波（docs/plan/M1.md の C-1、C-2）。</summary>
public sealed class GprTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private GprSolver<float, Fp32> Single(ContinuumGrid grid, IReadOnlyList<ContinuumBody> bodies) => new(devices.AcceleratorFor(DeviceRole.Physics), grid, bodies);

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    [InlineData(true, true)]
    public void Elastic_waves_are_accurate_to_second_order(bool shear, bool oblique)
    {
        var (_, coarse) = Scenarios.PeriodicWave(Single, shear, 16, oblique);
        var (speed, fine) = Scenarios.PeriodicWave(Single, shear, 32, oblique);
        var order = Math.Log2(coarse / fine);
        Assert.InRange(speed, 0.99, 1.01);
        Assert.True(order >= 1.9, $"次数 {order:F2}");
    }

    [Fact]
    public void Mass_momentum_and_energy_are_conserved()
    {
        const double h = 0.01;
        using var solver = Single(new(12, 10, 8, h, Edge.Periodic, Edge.Periodic, Edge.Periodic), [new(Scenarios.Rubber, _ => true, Vector3D.Zero, Vector3D.One,
            p => new(1 + Math.Sin(2 * Math.PI * p.Y / (10 * h)), Math.Cos(2 * Math.PI * p.Z / (8 * h)), Math.Sin(2 * Math.PI * p.X / (12 * h))))]);
        var before = solver.Totals()[0];
        solver.Step(100);
        var after = solver.Totals()[0];
        Assert.InRange(after.Mass / before.Mass - 1, -5e-5, 5e-5);
        Assert.InRange((after.Momentum - before.Momentum).Length / before.Momentum.Length, 0, 5e-5);
        Assert.InRange(after.Energy / before.Energy - 1, -5e-3, 5e-3);
        Assert.True(after.ElasticEnergy > 0.1 * before.KineticEnergy);
    }
}
