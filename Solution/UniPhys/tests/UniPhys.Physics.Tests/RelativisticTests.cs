using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Fields;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>光速に近い速さで動く流体と弾性体。合格とする差は docs/plan/M6.md の値。</summary>
public sealed class RelativisticTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private ILGPU.Runtime.Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    /// <summary>厳密解そのものを、公表されている値（Martí–Müller 2003、問題1）で確かめる。</summary>
    [Fact]
    public void Exact_solution_matches_the_published_one()
    {
        var middle = new RelativisticRiemannProblem(5.0 / 3, new(10, Vector3D.Zero, 13.33), new(1, Vector3D.Zero, 1e-6)).Middle;
        Assert.Equal(0.714, middle.Speed, 5e-3);
        Assert.Equal(0.828, middle.ShockSpeed, 5e-3);
        Assert.Equal(1.448, middle.Pressure, 1e-2);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    public void Shock_tube_matches_the_exact_states(int axis)
    {
        var (worst, shock) = RelativisticScenarios.ShockTube(Accelerator, axis: axis);
        Assert.InRange(worst, 0, 0.01);
        Assert.InRange(shock, 0.99, 1.01);
    }

    /// <summary>動く物質の中の波の速さは、足し算ではなく、速度の合成則に従う。</summary>
    [Theory]
    [InlineData(0, true, true, 0)]
    [InlineData(0.8, true, true, 0)]
    [InlineData(0.8, true, false, 1)]
    [InlineData(0.8, false, true, 2)]
    [InlineData(0.8, false, false, 0)]
    public void Elastic_waves_follow_the_velocity_addition(double flow, bool shear, bool ahead, int axis)
    {
        var (speed, exact, amplitude) = RelativisticScenarios.ElasticWave(Accelerator, flow, shear, ahead, axis: axis);
        Assert.Equal(exact, speed, 0.01 * Math.Abs(exact));
        Assert.InRange(amplitude, 0.95, 1.01);
    }

    /// <summary>引き延ばされた物質は、張力が運動量の一部を打ち消すので、張力の無い物より少し速くなる。</summary>
    [Fact]
    public void Bells_string_is_stretched_and_its_tension_carries_momentum()
    {
        var (gamma, exact, loose) = RelativisticScenarios.Spaceship(Accelerator);
        Assert.Equal(exact, gamma, 0.01 * exact);
        Assert.True(exact > 1.04 * loose);
    }

    /// <summary>向かい合う流れが境目で渦を巻いても、合計は変わらず、速さは光速を超えない。</summary>
    [Theory]
    [InlineData(0)]
    [InlineData(0.2)]
    public void Fast_shear_flow_conserves_everything(double shearSpeed)
    {
        const int cells = 48;
        var ring = (FieldEdge.Periodic, FieldEdge.Periodic, FieldEdge.Periodic);
        using var solver = new RelativisticSolver(Accelerator, new(cells, cells, 1, 1.0 / cells, ring), new(4.0 / 3, 1, shearSpeed > 0 ? 0.1 : 0, shearSpeed),
            p => new(1, new(0.7 * Math.Sin(2 * Math.PI * p.Y), 0.3 * Math.Sin(2 * Math.PI * p.X), 0), shearSpeed > 0 ? 0 : 0.5));
        var before = solver.Totals();
        solver.Advance(0.6);
        var after = solver.Totals();
        Assert.Equal(1, after.Mass / before.Mass, 1e-6);
        Assert.Equal(before.Energy, after.Energy, 1e-5 * before.Energy);
        Assert.InRange((after.Momentum - before.Momentum).Length, 0, 1e-5);
        Assert.All(solver.Read(), s => Assert.True(s.Density > 0 && s.Velocity.Length < 1));
    }

    /// <summary>L-11: 軸のまわりに一様とした計算は、同じ流れを直線の座標で解いたものと合う。</summary>
    [Fact]
    public void Round_flow_matches_the_flat_one()
    {
        var (density, pressure) = RelativisticScenarios.CylinderBlast(Accelerator);
        Assert.InRange(density, 0, 0.01);
        Assert.InRange(pressure, 0, 0.01);
    }

    /// <summary>L-12: 噴流の先端は、両側の運動量がつり合う速さで進む。</summary>
    [Theory]
    [InlineData(7, 0.01, 6)]
    [InlineData(2, 0.1, 6)]
    public void Head_of_a_jet_advances_at_the_balanced_speed(double gamma, double light, double mach)
    {
        var (speed, expected) = RelativisticScenarios.JetHead(Accelerator, gamma, light, mach);
        Assert.InRange(speed / expected, 0.8, 1.2);
    }

    /// <summary>静かな気体は、軸のまわりに一様とした計算でも静かなままで、質量も変わらない。</summary>
    [Fact]
    public void Still_gas_stays_still_around_the_axis()
    {
        using var solver = new RelativisticSolver(Accelerator, new(16, 16, 1, 1.0 / 16, (FieldEdge.Open, FieldEdge.Open, FieldEdge.Open)), new(5.0 / 3), _ => new(1, Vector3D.Zero, 0.1), nozzle: new(0, 0));
        solver.Advance(2);
        Assert.All(solver.Read(), s => Assert.True(s.Velocity.Length < 1e-5 && Math.Abs(s.Density - 1) < 1e-5));
    }

    [Fact]
    public void Matter_with_sound_faster_than_light_is_refused() => Assert.Throws<ArgumentException>(() =>
        new RelativisticSolver(Accelerator, new(8, 1, 1, 1, (FieldEdge.Periodic, FieldEdge.Periodic, FieldEdge.Periodic)), new(1.4, 1, 0.9, 0.5), _ => new(1, Vector3D.Zero, 0)));
}
