using UniPhys.Compute;
using UniPhys.Physics.Fields;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>電磁場（Maxwell 方程式）。単位は c = ε₀ = μ₀ = 1。合格とする差は docs/plan/M5.md の値。</summary>
public sealed class FieldTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private ILGPU.Runtime.Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    [Fact]
    public void Metal_box_rings_at_the_exact_frequency() => Assert.InRange(FieldScenarios.Cavity(Accelerator), 0.995, 1.005);

    [Fact]
    public void Dipole_radiates_as_larmor_predicts()
    {
        var (power, pattern) = FieldScenarios.Dipole(Accelerator);
        Assert.InRange(power, 0.98, 1.02);
        Assert.InRange(pattern, 0, 0.02);
    }

    [Fact]
    public void Energy_and_charge_are_accounted_for()
    {
        var (energy, charge, heat) = FieldScenarios.Balance(Accelerator);
        Assert.InRange(energy, -1e-4, 1e-4);
        Assert.InRange(charge, 0, 1e-4);
        Assert.InRange(heat, 0.01, 1);
    }

    /// <summary>短い波も、領域の幅と同じくらい長い波も、端から戻らない。</summary>
    [Theory]
    [InlineData(5)]
    [InlineData(10)]
    [InlineData(20)]
    public void Waves_leave_through_an_open_edge(double width) => Assert.InRange(FieldScenarios.Echo(Accelerator, width), 0, 1e-3);

    /// <summary>誤差は、格子の幅の2乗に比例して減る。</summary>
    [Fact]
    public void Dielectric_slab_reflects_as_predicted()
    {
        var (coarse, fine) = (FieldScenarios.Slab(Accelerator, 10), FieldScenarios.Slab(Accelerator, 20));
        Assert.InRange(coarse.Reflected / fine.Reflected, 3.5, 4.5);
        Assert.InRange(coarse.Passed / fine.Passed, 3.5, 4.5);
        Assert.InRange(fine.Reflected, 0, 0.02);
        Assert.InRange(fine.Passed, 0, 0.02);
    }

    [Fact]
    public void Wave_sinks_into_a_conductor_to_the_skin_depth() => Assert.InRange(FieldScenarios.SkinDepth(Accelerator), 0.98, 1.02);

    /// <summary>電気をどれだけよく通しても発散せず、場は中に入らない。</summary>
    [Fact]
    public void Excellent_conductor_stays_stable_and_keeps_the_field_out()
    {
        var grid = new FieldGrid(16, 16, 16, 1, (FieldEdge.Conductor, FieldEdge.Conductor, FieldEdge.Conductor));
        using var solver = new MaxwellSolver(Accelerator, grid, p => p.X > 8 ? new FieldMatter(1, 1, 1e6) : new(1), [new(2, grid.Index(4, 8, 8), 1)]);
        solver.Step(1000, t => Math.Exp(-Math.Pow((t - 20) / 4, 2)));
        var state = solver.Read();
        Assert.InRange(state.Energy, 0, solver.Work * (1 + 1e-4));
        var outside = Largest(x => x < 7);
        Assert.InRange(Largest(x => x > 9), 0, outside * 1e-3);

        double Largest(Func<int, bool> chosen) => state.Electric.Where((_, i) => chosen(i % grid.Count % grid.X)).Max(Math.Abs);
    }

    [Fact]
    public void Impossible_edges_are_refused()
    {
        Assert.Throws<ArgumentException>(() => new MaxwellSolver(Accelerator, new(16, 1, 1, 1, (FieldEdge.Open, FieldEdge.Periodic, FieldEdge.Periodic))));
        Assert.Throws<ArgumentException>(() => new MaxwellSolver(Accelerator, new(64, 1, 1, 1, (FieldEdge.Open, FieldEdge.Conductor, FieldEdge.Periodic))));
    }

    /// <summary>電波が去った後には、クーロンの法則とビオ–サバールの法則が残る。</summary>
    [Fact]
    public void Coulombs_law_emerges_when_the_waves_have_left() => Assert.InRange(FieldScenarios.Coulomb(Accelerator), 0.99, 1.01);

    [Fact]
    public void Biot_savart_emerges_from_a_steady_current() => Assert.InRange(FieldScenarios.SquareLoop(Accelerator), 0.99, 1.01);
}
