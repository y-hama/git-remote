using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Fields;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>磁場を持つ流体（理想 MHD）。合格とする差は docs/plan/M5.md の値。</summary>
public sealed class PlasmaTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private ILGPU.Runtime.Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    public void Alfven_wave_runs_along_the_field_at_the_exact_speed(int axis)
    {
        var (speed, amplitude) = PlasmaScenarios.Alfven(Accelerator, 32, axis);
        Assert.InRange(speed, 0.99, 1.01);
        Assert.InRange(amplitude, 0.95, 1.001);
    }

    [Fact]
    public void Shock_tube_matches_the_exact_states() => Assert.InRange(PlasmaScenarios.ShockTube(Accelerator), 0, 0.01);

    /// <summary>衝撃波が生まれても、質量、運動量、エネルギーの合計は変わらず、磁場の湧き出しも生まれない。</summary>
    [Fact]
    public void Turbulence_conserves_everything_and_creates_no_magnetic_charge()
    {
        const int cells = 64;
        using var solver = PlasmaScenarios.OrszagTang(Accelerator, cells);
        var before = solver.Totals();
        solver.Advance(0.5);
        var after = solver.Totals();
        Assert.Equal(1, after.Mass / before.Mass, 1e-6);
        Assert.Equal(1, after.Energy / before.Energy, 1e-6);
        Assert.InRange((after.Momentum - before.Momentum).Length / before.Mass, 0, 1e-6);
        Assert.InRange(after.Divergence, 0, 1e-5);
        var state = solver.Read();
        Assert.All(state, s => Assert.True(s.Density > 0 && s.Pressure > 0));
        // 初めの状態は、中心のまわりに半周させると重なる。計算もその対称性を保つ。
        for (var i = 0; i < state.Length; i++)
            Assert.InRange(Math.Abs(state[i].Pressure - state[^(i + 1)].Pressure), 0, 2e-3);
    }

    [Fact]
    public void Conducting_walls_are_refused() => Assert.Throws<ArgumentException>(() =>
        new PlasmaSolver(Accelerator, new(8, 1, 1, 1, (FieldEdge.Conductor, FieldEdge.Periodic, FieldEdge.Periodic)), _ => new(1, Vector3D.Zero, 1, Vector3D.Zero)));
}
