using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>流体の性質の、温度の表。</summary>
public sealed class WaterCurveTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private WaterSolver<float, Fp32> Warm(FluidGrid grid, FluidMaterial material, Vector3D acceleration, WaterHeat heat) =>
        new(devices.AcceleratorFor(DeviceRole.Physics), grid, material, _ => 1, _ => Vector3D.Zero, acceleration, heat: heat);

    private static HeatCurve Water(string property) => new(MaterialLibrary.Entry("water", property)!.Table);

    [Fact]
    public void A_viscosity_table_gives_the_flow_of_theory() => Assert.InRange(WaterScenarios.ThickeningFlow(Warm, 16, table: true), 0, 0.02);

    /// <summary>熱伝導率が温度で変わる時、定常の温度は ∫k dT が高さに比例する（キルヒホッフの変換）。</summary>
    [Fact]
    public void A_conductivity_table_gives_the_steady_profile_of_theory()
    {
        // k は 300 K で 1、400 K で 3。初めの温度 350 K での値は 2。
        var heat = new WaterHeat(2, 1, 0, _ => 350, 400, 300) { Curves = new(null, null, new([(300, 1), (400, 3)])) };
        using var solver = Warm(new(1, 1, 16, 1.0 / 16, EdgeZ: FluidEdge.Wall), new(1, 0, 1, 1, 1), Vector3D.Zero, heat);
        while (solver.Time < 2)
            solver.Step();
        var cells = solver.Temperatures();
        for (var i = 0; i < cells.Length; i++)
        {
            var exact = 300 + (Math.Sqrt(1 + 0.04 * 200 * (1 - (i + 0.5) / 16)) - 1) / 0.02;
            Assert.InRange(cells[i].Temperature - exact, -0.3, 0.3);
        }
    }

    /// <summary>水は 4 ℃で最も重い。4 ℃の水と 0 ℃の水を並べると、冷たい 0 ℃の水の方が上がる。</summary>
    [Fact]
    public void Water_at_zero_degrees_rises_next_to_water_at_four_degrees()
    {
        const double width = 0.1;
        var heat = new WaterHeat(0.57, 4200, 2.07e-4, p => p.X < width / 2 ? 277.13 : 273.16) { Curves = new(Water("density"), null, null) };
        using var solver = Warm(new(16, 1, 16, width / 16, FluidEdge.Wall, FluidEdge.Periodic, FluidEdge.Wall), FluidMaterial.Water, new(0, 0, -9.80665), heat);
        while (solver.Time < 2)
            solver.Step();
        double Rise(bool right) => solver.Samples().Where(s => (s.Position.X > width / 2) == right).Average(s => s.Velocity.Z);
        Assert.True(Rise(true) > 1e-4, $"0 ℃の側 {Rise(true)}, 4 ℃の側 {Rise(false)}");
        Assert.True(Rise(false) < -1e-4);
    }
}
