using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>縮まない水と水面。粗い格子での確認で、32格子の測定は UniPhys.Bench で行う。</summary>
public sealed class WaterTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private WaterSolver<float, Fp32> Single(FluidGrid grid, FluidMaterial material, Func<Vector3D, double> fill, Func<Vector3D, Vector3D> velocity, Vector3D acceleration) =>
        new(devices.AcceleratorFor(DeviceRole.Physics), grid, material, fill, velocity, acceleration);

    [Fact]
    public void Vortices_decay_at_the_rate_of_viscosity() => Assert.InRange(FluidScenarios.TaylorGreen(WaterScenarios.Filled(Single), 8), 0.97, 1.03);

    [Fact]
    public void Flow_between_walls_develops_as_in_theory() => Assert.InRange(FluidScenarios.Poiseuille(WaterScenarios.Filled(Single), 8, 0.3), 0, 0.01);

    /// <summary>水面が無くても、圧力が決まり、長く動かしても崩れない。</summary>
    [Fact]
    public void Full_box_of_water_stays_still()
    {
        var (pressure, speed) = FluidScenarios.StillWater(WaterScenarios.Filled(Single), 8, steps: 1000);
        Assert.InRange(pressure, 0, 0.001);
        Assert.InRange(speed, 0, 1e-4);
    }

    [Fact]
    public void Water_with_a_surface_stays_still()
    {
        var (pressure, speed) = WaterScenarios.StillPool(Single, 8);
        Assert.InRange(pressure, 0.999, 1.001);
        Assert.InRange(speed, 0, 1e-3);
    }

    [Fact]
    public void Water_sloshes_with_the_period_of_gravity_waves()
    {
        var (period, amplitude) = WaterScenarios.Sloshing(Single, 8);
        Assert.InRange(period, 0.98, 1.02);
        Assert.InRange(amplitude, 0.95, 1.02);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(6)]
    public void Collapsing_column_keeps_its_mass_and_never_gains_energy(int width)
    {
        var (mass, gain, fill, left) = WaterScenarios.DamBreak(Single, 8, width);
        Assert.InRange(mass, -1e-5, 1e-5);
        Assert.InRange(gain, 0, 0.01);
        Assert.InRange(fill, 0, 1.01);
        Assert.InRange(left, 0.3, 0.95);
    }

    /// <summary>空中の水は、形を変えずに落ちる。重心は格子の中心で測るので、格子の幅の数%だけずれる。</summary>
    [Fact]
    public void Block_of_water_falls_without_changing_shape()
    {
        var grid = new FluidGrid(12, 12, 24, 1.0 / 12, FluidEdge.Wall, FluidEdge.Wall, FluidEdge.Wall);
        using var solver = Single(grid, FluidMaterial.Water, p => p.Z is > 1.2 and < 1.7 && Math.Abs(p.X - 0.5) < 0.26 && Math.Abs(p.Y - 0.5) < 0.26 ? 1 : 0, _ => new(0.3, 0, 0), new(0, 0, -WaterScenarios.Gravity));
        Vector3D Center() => solver.Samples().Aggregate(Vector3D.Zero, (sum, s) => sum + s.Position * s.Mass) * (1 / solver.Totals()[0].Mass);
        var start = Center();
        solver.RunUntil(0.3);
        var moved = Center() - start;
        Assert.InRange(moved.X, 0.088, 0.092);
        Assert.InRange(moved.Z, -WaterScenarios.Gravity * 0.045 - 0.01, -WaterScenarios.Gravity * 0.045 + 0.01);
        Assert.True(solver.Samples().All(s => (s.Velocity - new Vector3D(0.3, 0, -WaterScenarios.Gravity * 0.3)).Length < 0.01));
    }
}
