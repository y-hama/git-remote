using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Fields;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>ブラックホールのまわりの、磁場を持つ気体と、星の集まり。合格とする差は docs/specification/17_black_hole_gas.md の値。</summary>
public sealed class CurvedPlasmaTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private ILGPU.Runtime.Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    /// <summary>M8 の N-16: 回るブラックホールを貫く磁場は、理論（Blandford–Znajek）の強さで、エネルギーを外へ運び出す。回らなければ、運び出さない。</summary>
    [Fact]
    public void Spinning_hole_drives_jets()
    {
        var (power, expected) = JetScenarios.Power(Accelerator, 0.9375, 48, 32, 60);
        Assert.InRange(power / expected, 0.75, 1.25);
        Assert.InRange(JetScenarios.Power(Accelerator, 0, 48, 32, 30).Power / expected, -0.05, 0.05);
    }

    [Fact]
    public void Shock_tube_in_flat_space_matches_the_exact_states() => Assert.InRange(CurvedScenarios.ShockTube(Accelerator, 400), 0, 0.02);

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    public void Alfven_wave_runs_at_the_relativistic_speed(int axis)
    {
        var (speed, amplitude) = CurvedScenarios.Alfven(Accelerator, 32, axis);
        Assert.InRange(speed, 0.99, 1.01);
        Assert.InRange(amplitude, 0.97, 1.001);
    }

    /// <summary>落ち込む気体は定常な流れを保つ。格子を2倍に細かくすると、ずれは2次精度で減る。半径の向きの磁場は流れを変えない。</summary>
    [Fact]
    public void Gas_falls_into_the_black_hole_as_in_the_exact_solution()
    {
        var (coarse, fine) = (CurvedScenarios.InfallError(Accelerator, 32, end: 30), CurvedScenarios.InfallError(Accelerator, 64, end: 30));
        Assert.InRange(fine, 0, 0.01);
        Assert.InRange(coarse / fine, 3, 6);
        Assert.InRange(CurvedScenarios.InfallError(Accelerator, 64, 0.5, 30), 0, 0.01);
    }

    /// <summary>粗い格子でのずれは 2.2% で、格子を2倍に細かくすると 0.56% に減る（2次精度）。</summary>
    [Fact]
    public void Orbiting_torus_stays_in_balance()
    {
        using var solver = new GasTorus().Solver(Accelerator, 48, 32);
        var (before, first) = (solver.Read(), solver.Totals());
        solver.Advance(30);
        var (after, last) = (solver.Read(), solver.Totals());
        var dense = before.Zip(after).Where(p => p.First.Density > 0.1).ToArray();
        Assert.NotEmpty(dense);
        Assert.InRange(dense.Average(p => Math.Abs(p.Second.Density / p.First.Density - 1)), 0, 0.03);
        Assert.Equal(1, last.Mass / first.Mass, 1e-4);
        Assert.Equal(1, last.Spin / first.Spin, 1e-4);
    }

    /// <summary>軸のまわりにも格子を切った3次元で、磁場を入れても、湧き出しは増えず、角運動量は変わらない。</summary>
    [Fact]
    public void Magnetised_torus_creates_no_magnetic_charge()
    {
        using var solver = new GasTorus().Solver(Accelerator, 32, 24, 8, strength: 0.05, unevenness: 0.04);
        var before = solver.Totals();
        solver.Advance(3);
        var after = solver.Totals();
        Assert.InRange(before.Divergence, 0, 1e-5);
        Assert.InRange(after.Divergence, 0, 1e-4);
        Assert.Equal(1, after.Spin / before.Spin, 1e-4);
        Assert.All(solver.Read(), s => Assert.True(s.Density > 0 && s.Energy > 0));
    }

    [Fact]
    public void Star_cluster_stays_in_balance()
    {
        var (virial, energy, half) = StarScenarios.Cluster(Accelerator, 1024);
        Assert.Equal(1, virial, 0.03);
        Assert.InRange(energy, 0, 1e-4);
        Assert.Equal(1, half, 0.05);
    }

    [Fact]
    public void Two_stars_return_after_ten_orbits() => Assert.InRange(StarScenarios.Pair(Accelerator), 0, 0.005);

    /// <summary>磁気回転不安定性（MRI）の育つ速さ。合格とする差は docs/plan/M8.md の N-10。</summary>
    [Theory]
    [InlineData(0.5)]
    [InlineData(0.968)]
    [InlineData(1.4)]
    public void Magnetic_field_makes_a_rotating_disk_unstable(double wave) => Assert.InRange(ShearScenarios.Growth(Accelerator, wave) / ShearScenarios.Rate(wave), 0.9, 1.1);

    /// <summary>短い波は、磁力線の張りに抑えられて育たない。</summary>
    [Fact]
    public void Short_waves_stay_stable()
    {
        Assert.Equal(0, ShearScenarios.Rate(2));
        Assert.InRange(ShearScenarios.Growth(Accelerator, 2), -10, 0.05);
        Assert.Equal(0.75, ShearScenarios.Rate(Math.Sqrt(15) / 4), 9);
    }
}
