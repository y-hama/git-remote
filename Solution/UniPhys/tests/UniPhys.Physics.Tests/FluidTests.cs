using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>GPR の流体（docs/plan/M2.md の G-10、G-11）。粗い格子での確認で、合格基準（32格子）の測定は UniPhys.Bench で行う。</summary>
public sealed class FluidTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private FluidSolver<float, Fp32> Single(FluidGrid grid, FluidMaterial material, Func<Vector3D, FluidPoint> initial, Vector3D acceleration) =>
        new(devices.AcceleratorFor(DeviceRole.Physics), grid, material, initial, acceleration);

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    public void Shock_tube_agrees_with_the_exact_solution(int axis)
    {
        var (density, contact, shock) = FluidScenarios.ShockTube(Single, 32, axis);
        Assert.InRange(density, 0, 0.025);
        Assert.InRange(contact, -1, 1);
        Assert.InRange(shock, -1, 1);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    public void Pressure_balances_the_weight_of_still_fluid(int axis)
    {
        var (pressure, speed) = FluidScenarios.Hydrostatic(Single, 8, axis);
        Assert.InRange(pressure, 0, 0.001);
        Assert.InRange(speed, 0, 1e-4);
    }

    /// <summary>音速も粘性も本物の水で、わずかな圧縮が FP32 の丸めに埋もれない。</summary>
    [Fact]
    public void Real_water_stays_still_in_single_precision()
    {
        var (pressure, speed) = FluidScenarios.StillWater(Single, 8);
        Assert.InRange(pressure, 0, 0.001);
        Assert.InRange(speed, 0, 1e-5);
    }

    /// <summary>流れ始めの誤差は、壁の間が16格子で 4%。</summary>
    [Fact]
    public void Flow_between_walls_develops_as_in_theory() => Assert.InRange(FluidScenarios.Poiseuille(Single, 8, 0.3), 0, 0.06);

    [Fact]
    public void Vortices_decay_faster_only_by_the_error_of_the_grid()
    {
        var (coarse, fine) = (FluidScenarios.TaylorGreen(Single, 4, reynolds: 10) - 1, FluidScenarios.TaylorGreen(Single, 8, reynolds: 10) - 1);
        Assert.InRange(fine, -0.02, 0.1);
        Assert.True(coarse / fine > 4, $"{coarse:F3} → {fine:F3}");
    }

    /// <summary>斜めの衝撃波を含む流れでも、質量、運動量、全エネルギーが変わらない。</summary>
    [Fact]
    public void Mass_momentum_and_energy_are_conserved()
    {
        var gas = FluidMaterial.IdealGas(1, 1, 1.4, 0.01);
        using var solver = Single(new(12, 12, 12, 1.0 / 12), gas, p =>
            (p - new Vector3D(0.4, 0.5, 0.6)).Length < 0.25 ? new(2, 4, new(0.3, 0.2, -0.1)) : new(1, 0, Vector3D.Zero), Vector3D.Zero);
        var before = solver.Totals()[0];
        solver.Step(200);
        var after = solver.Totals()[0];
        Assert.InRange(after.Mass / before.Mass, 1 - 1e-5, 1 + 1e-5);
        Assert.InRange((after.Momentum - before.Momentum).Length / before.Momentum.Length, 0, 1e-4);
        // エネルギーは基準の状態との差なので、気体が持つ全エネルギーと比べる。
        Assert.InRange((after.Energy - before.Energy) / 2.5, -1e-5, 1e-5);
        Assert.True(after.KineticEnergy > 0);
    }
}
