using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>何も触れていない軟らかい球。表面の計算がエネルギーを生んだり失ったりしないことを確かめる。</summary>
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

    [Fact]
    public void Strongly_squeezed_soft_ball_does_not_blow_up()
    {
        var (kinetic, mass) = Run(p => new Vector3D(p.X - Middle.X, -(p.Y - Middle.Y) / 2, -(p.Z - Middle.Z) / 2) * (0.4 / Radius), 2);
        Assert.InRange(kinetic, 0, 1.01);
        Assert.InRange(mass, 0.999, 1.001);
    }
}
