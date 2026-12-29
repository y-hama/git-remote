using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>軟らかい球。大きく揺れても、回っても、ぶつかっても、表面の計算がエネルギーを生んで壊れないことを確かめる。</summary>
public class GprBallTests
{
    private const double Radius = 0.2;
    private static readonly Vector3D Middle = new(0.4, 0.5, 0.5);

    /// <summary>ゴムに近い（ポアソン比 0.49）球を、重力の無い空間に置く。速さは横波の 0.3〜0.4 倍。</summary>
    private static (double Kinetic, double Mass) Run(Func<Vector3D, Vector3D> velocity, double seconds)
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        const double shear = 1, bulk = 50;
        var material = new ElasticMaterial(1, 9 * bulk * shear / (3 * bulk + shear), (3 * bulk - 2 * shear) / (2 * (3 * bulk + shear)));
        var grid = new ContinuumGrid(20, 16, 16, 1.0 / 16);
        var reach = new Vector3D(Radius, Radius, Radius);
        var body = new ContinuumBody(material, p => (p - Middle).Length < Radius, Middle - reach, Middle + reach, velocity);
        using var solver = new GprSolver<float, Fp32>(devices.AcceleratorFor(DeviceRole.Physics), grid, [body]);
        var start = solver.Totals()[0];
        var first = start.KineticEnergy;
        solver.Step((int)Math.Ceiling(seconds / solver.TimeStep));
        var end = solver.Totals()[0];
        return (end.KineticEnergy / first, end.Mass / start.Mass);
    }

    [Fact]
    public void Spinning_soft_ball_keeps_spinning()
    {
        var (kinetic, mass) = Run(p => Vector3D.Cross(new(0, 0, 1.5), p - Middle), 2);
        Assert.InRange(kinetic, 0.8, 1.01);
        Assert.InRange(mass, 0.999, 1.001);
    }

    [Theory]
    [InlineData(0.4, 0)]
    [InlineData(0.8, 0)]
    [InlineData(0.3, 4)]
    public void Strongly_shaken_soft_ball_does_not_blow_up(double squeeze, double spin)
    {
        var (kinetic, mass) = Run(p => new Vector3D(p.X - Middle.X, -(p.Y - Middle.Y) / 2, -(p.Z - Middle.Z) / 2) * (squeeze / Radius)
            + Vector3D.Cross(new(0, 0, spin), p - Middle), 6);
        Assert.InRange(kinetic, 0, 1.01);
        Assert.InRange(mass, 0.999, 1.001);
    }

    [Fact]
    public void Colliding_soft_balls_do_not_blow_up()
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        const double shear = 1, bulk = 50, speed = 0.2;
        var material = new ElasticMaterial(1, 9 * bulk * shear / (3 * bulk + shear), (3 * bulk - 2 * shear) / (2 * (3 * bulk + shear)));
        var grid = new ContinuumGrid(24, 16, 16, 1.0 / 16);
        var reach = new Vector3D(Radius, Radius, Radius);
        ContinuumBody Ball(double x, double v)
        {
            var center = new Vector3D(x, 0.5, 0.5);
            return new(material, p => (p - center).Length < Radius, center - reach, center + reach, _ => new Vector3D(v, 0, 0));
        }
        using var solver = new GprSolver<float, Fp32>(devices.AcceleratorFor(DeviceRole.Physics), grid, [Ball(0.52, speed), Ball(0.98, -speed)]);
        var start = solver.Totals()[0];
        solver.Step((int)Math.Ceiling(1.5 / solver.TimeStep));
        var end = solver.Totals()[0];
        Assert.InRange(end.Mass / start.Mass, 0.999, 1.001);
        // ぶつかった後は離れていき、運動エネルギーは増えない。
        Assert.InRange(end.KineticEnergy / start.KineticEnergy, 0.1, 1.0);
    }
}
