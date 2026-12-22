using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>
/// 検証用 MPM と理論の照合。1件30秒以内に収めるため格子を粗くしてあり、合否の判定は計測ツール（UniPhys.Bench）の細かい格子で行う。
/// </summary>
public sealed class MpmTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private MpmSolver<float, Fp32> Single(ContinuumGrid grid, IReadOnlyList<ContinuumBody> bodies) => new(devices.AcceleratorFor(DeviceRole.Physics), grid, bodies);
    private MpmSolver<double, Fp64> Double(ContinuumGrid grid, IReadOnlyList<ContinuumBody> bodies) => new(devices.AcceleratorFor(DeviceRole.Physics), grid, bodies);

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Elastic_waves_travel_at_the_theoretical_speed(bool shear)
    {
        var single = Scenarios.WaveSpeed(Single, shear, 24);
        Assert.InRange(single, 0.99, 1.01);
        Assert.InRange(Scenarios.WaveSpeed(Double, shear, 24) - single, -1e-3, 1e-3);
    }

    // 厚さあたり4格子では約 1.4% 低く出る。合格基準の 2.5% は、8格子以上で判定する。
    [Fact]
    public void Free_beam_vibrates_near_the_theoretical_frequency() => Assert.InRange(Scenarios.BeamFrequency(Single, 4), 0.96, 1.04);

    [Fact]
    public void Rubber_balls_bounce_and_separate()
    {
        var r = Scenarios.Collision(Single, 6);
        // 粗い格子では、触れる面が3格子に満たず、時間が短く、跳ね返りが弱く出る。
        Assert.InRange(r.ContactTime / Scenarios.CollisionTheoryTime, 0.8, 1.1);
        Assert.InRange(r.Restitution, 0.85, 1);
        var scale = Math.Abs(r.Before[0].Momentum.Z);
        Assert.InRange((r.After[0].Momentum.Z + r.After[1].Momentum.Z - r.Before[0].Momentum.Z - r.Before[1].Momentum.Z) / scale, -5e-5, 5e-5);
        Assert.True(r.After[0].Momentum.Z < 0 && r.After[1].Momentum.Z > 0);
    }

    [Fact]
    public void Spinning_body_keeps_its_angular_momentum_and_result_is_reproducible()
    {
        MpmSolver<float, Fp32> Create() => Single(new(24, 24, 24, 0.01), [new(Scenarios.Rubber, _ => true, new(0.08, 0.06, 0.08), new(0.16, 0.18, 0.16),
            p => Vector3D.Cross(new(5, 3, 10), p - new Vector3D(0.12, 0.12, 0.12)))]);
        using var first = Create();
        using var second = Create();
        var before = first.Totals()[0];
        first.Step(100);
        second.Step(100);
        var change = first.Totals()[0].AngularMomentum - before.AngularMomentum;
        Assert.InRange(change.Length / before.AngularMomentum.Length, 0, 0.005);
        Assert.Equal(first.Samples(), second.Samples());
    }
}
