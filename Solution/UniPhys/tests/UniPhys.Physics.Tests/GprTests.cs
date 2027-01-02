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

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Free_surfaces_reflect_waves_at_the_right_place(bool shear) => Assert.InRange(Scenarios.WaveSpeed(Single, shear, 24), 0.99, 1.01);

    /// <summary>粗い格子での確認。合格基準（厚さ8格子以上）の測定は UniPhys.Bench で行う。</summary>
    [Fact]
    public void Free_beam_vibrates_near_the_theoretical_frequency() => Assert.InRange(Scenarios.BeamFrequency(Single, 3), 0.93, 1.05);

    /// <summary>粗い格子での確認。形のずれは半径3格子で 2.8%、8格子で 0.6%。合格基準（半径32格子で 1%）の測定は UniPhys.Bench で行う。</summary>
    [Fact]
    public void Ball_flying_through_vacuum_keeps_its_volume_and_shape()
    {
        var (volume, ratio) = Scenarios.FreeFlight(Single, 3);
        Assert.InRange(volume, -0.005, 0.005);
        Assert.InRange(ratio, -0.05, 0.05);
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

    /// <summary>
    /// 衝突の勢いが熱にならないことを、粗い格子（半径8格子）で確かめる。面の両側の応力の差を全部打ち消すと、反発係数は 0.67、
    /// 接触時間は理論より 9% 長かった。今は 0.83、3.4%。細かい格子は UniPhys.Bench の `elastic` で測る。
    /// </summary>
    [Fact]
    public void Ball_bouncing_on_a_plane_keeps_most_of_its_speed()
    {
        var (time, restitution, _) = Scenarios.PlaneCollision((grid, bodies, gravity, solids) =>
            new GprSolver<float, Fp32>(devices.AcceleratorFor(DeviceRole.Physics), grid, bodies, 0.25, gravity, solids), 8, 0.3);
        Assert.InRange(time / Scenarios.PlaneTheoryTime, 0.95, 1.05);
        Assert.InRange(restitution, 0.8, 1);
    }

    /// <summary>板の衝突で接触を確認する。ゴム球の衝突（C-5〜C-8）は時間がかかるため、UniPhys.Bench で測る。</summary>
    [Fact]
    public void Rubber_slabs_bounce_and_conserve_energy()
    {
        var r = Scenarios.SlabCollision(Single, 16);
        Assert.InRange(r.ContactTime, 0.95, 1.05);
        Assert.InRange(r.Restitution, 0.9, 1);
        var scale = Math.Abs(r.Before[0].Momentum.Z);
        Assert.InRange((r.After[0].Momentum.Z + r.After[1].Momentum.Z - r.Before[0].Momentum.Z - r.Before[1].Momentum.Z) / scale, -5e-5, 5e-5);
        Assert.InRange((r.After[0].Energy + r.After[1].Energy) / (r.Before[0].Energy + r.Before[1].Energy) - 1, -5e-3, 5e-3);
        Assert.True(r.After[0].Momentum.Z < 0 && r.After[1].Momentum.Z > 0);
    }
}
