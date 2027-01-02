using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>剛体極限（docs/plan/M1.md の C-9〜C-11）と「一体として扱う」グループ。</summary>
public sealed class RigidTests
{
    private static RigidSolver Rigid(ContinuumGrid grid, IReadOnlyList<ContinuumBody> bodies) => new(grid, bodies);

    [Fact]
    public void Free_rotation_follows_the_equations_of_a_rigid_body()
    {
        var (angle, strain) = Scenarios.FreeRotation(Rigid, 16);
        Assert.InRange(angle, 0, 0.1);
        Assert.InRange(strain, 0, 1e-9);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(1.6)]
    public void Steel_balls_exchange_velocity_along_the_line_of_centers(double offset)
    {
        var (velocity, energy) = Scenarios.SteelCollision(Rigid, 12, offset);
        Assert.InRange(velocity, 0, 0.005);
        Assert.InRange(energy, -1e-4, 1e-4);
    }

    [Fact]
    public void Time_step_is_not_limited_by_the_speed_of_sound()
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        var (rigid, elastic) = Scenarios.SteelTimeSteps(Rigid,
            (grid, bodies) => new GprSolver<float, Fp32>(devices.AcceleratorFor(DeviceRole.Physics), grid, bodies), 8);
        Assert.True(rigid >= 100 * elastic, $"{rigid / elastic:F0} 倍");
    }

    private const double h = 0.005;

    private static ContinuumBody Box(Vector3D min, Vector3D max, double speed, double density = 7850) =>
        new(Scenarios.Steel with { Density = density }, _ => true, min, max, _ => new(0, 0, speed));

    private static ConservedTotals Sum(ConservedTotals[] totals) => totals.Aggregate((a, b) => a + b);

    /// <summary>棒の端に小さな箱が当たる。棒を2つに分けて「一体」にしても、1本の棒と同じ動きになる。</summary>
    [Fact]
    public void Grouped_bodies_move_as_one()
    {
        var hammer = Box(Vector3D.Zero, new(0.02, 0.02, 0.02), 1);
        using var whole = Rigid(new(50, 50, 50, h), [Box(new(0, 0, 0.05), new(0.2, 0.02, 0.07), 0), hammer]);
        using var grouped = new RigidSolver(new(50, 50, 50, h),
            [Box(new(0, 0, 0.05), new(0.1, 0.02, 0.07), 0), Box(new(0.1, 0, 0.05), new(0.2, 0.02, 0.07), 0), hammer], [0, 0, 1]);
        while (whole.Time < 0.1)
        {
            whole.Step();
            grouped.Step();
        }
        var (one, two) = (whole.Totals(), grouped.Totals());
        var bar = two[0] + two[1];
        Assert.True(one[0].Momentum.Z > 0);
        // 触れたとみなす時の、わずかなすき間の分だけ違う。
        Assert.InRange((bar.Momentum - one[0].Momentum).Length / one[0].Momentum.Length, 0, 1e-5);
        Assert.InRange((bar.AngularMomentum - one[0].AngularMomentum).Length / one[0].AngularMomentum.Length, 0, 1e-5);
        Assert.InRange(bar.Energy / one[0].Energy - 1, -1e-5, 1e-5);
        // 棒は回っているので、2つの部分の速度は異なる。
        Assert.True((two[0].Momentum - two[1].Momentum).Length > 0.1 * bar.Momentum.Length);
    }

    /// <summary>密度の違う箱が角で当たり、回り始める。質量、運動量、角運動量、エネルギーは変わらない。</summary>
    [Fact]
    public void Impact_away_from_the_center_conserves_everything()
    {
        using var solver = Rigid(new(50, 50, 50, h),
            [Box(Vector3D.Zero, new(0.05, 0.05, 0.05), 1), Box(new(0.03, 0.01, 0.052), new(0.08, 0.06, 0.102), 0, 2700)]);
        var before = Sum(solver.Totals());
        while (solver.Time < 0.1)
            solver.Step();
        var after = Sum(solver.Totals());
        Assert.Equal(before.Mass, after.Mass);
        Assert.InRange((after.Momentum - before.Momentum).Length / before.Momentum.Length, 0, 1e-12);
        Assert.InRange((after.AngularMomentum - before.AngularMomentum).Length / before.AngularMomentum.Length, 0, 1e-7);
        Assert.InRange(after.Energy / before.Energy - 1, -1e-4, 1e-4);
        Assert.True(solver.Totals()[1].Momentum.Z > 0.1 * before.Momentum.Z);
    }

    /// <summary>球や箱だけでない形や水と組む場面はこの解き方になる。固定した物が支える力は、重さと一致する。</summary>
    [Fact]
    public void Support_from_fixed_bodies_equals_the_weight()
    {
        var floor = Box(Vector3D.Zero, new(0.1, 0.1, 0.02), 0) with { Fixed = true };
        var box = Box(new(0.03, 0.03, 0.02), new(0.07, 0.07, 0.06), 0);
        using var solver = new RigidSolver([floor, box], [h, h], gravity: new(0, 0, -9.80665));
        while (solver.Time < 0.5)
            solver.Step();
        var (start, from) = (solver.Tally(1).Normal, solver.Time);
        while (solver.Time < 1)
            solver.Step();
        var weight = solver.Totals()[1].Mass * 9.80665;
        Assert.InRange((solver.Tally(1).Normal - start) / (solver.Time - from) / weight, 0.999, 1.001);
    }

    [Fact]
    public void Bodies_at_rest_stay_at_rest()
    {
        using var solver = Rigid(new(50, 50, 50, h), [Box(Vector3D.Zero, new(0.05, 0.05, 0.05), 0), Box(new(0, 0, 0.05), new(0.05, 0.05, 0.1), 0)]);
        solver.Step(10);
        // 互いの引力の分だけ、ごくわずかに動く。
        Assert.InRange(Sum(solver.Totals()).Energy, 0, 1e-20);
        Assert.True(solver.Time > 0);
    }
}
