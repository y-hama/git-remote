using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;
using Xunit.Abstractions;

namespace UniPhys.Physics.Tests;

/// <summary>周りの媒質は、弾性体にも剛体と同じ式で働く。</summary>
public sealed class AirOnElasticTests(ITestOutputHelper output) : IDisposable
{
    private const double g = 9.80665, radius = 0.1, density = 20;
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private static ContinuumBody Ball(Vector3D center) => new(new ElasticMaterial(density, 2e5, 0.3), p => (p - center).Length < radius, center - Vector3D.One * radius, center + Vector3D.One * radius,
        _ => Vector3D.Zero)
    {
        Exact = (SolidShape.Sphere(radius), new Pose(center, QuaternionD.Identity)),
    };

    /// <summary>軽くて柔らかい球は、剛体の球と同じ速さで落ち着き、同じだけ風に流される。格子を使う時も使わない時も同じ。</summary>
    [Theory]
    [InlineData(false, 2.0)]
    [InlineData(true, 0.15)]
    public void A_soft_ball_feels_the_same_drag_as_a_rigid_one(bool gridded, double time)
    {
        var medium = Medium.Air with { Flow = new(4, 0, 0) };
        var start = new Vector3D(0, 0, 50);
        var body = Ball(start);
        using var soft = new ElasticField(devices.AcceleratorFor(DeviceRole.Physics), [body], [gridded], 0.04, gravity: new(0, 0, -g));
        soft.Surround(medium, default, default);
        var rigid = new RigidSolver([Ball(start)], [0.02], gravity: new(0, 0, -g));
        rigid.Surround(medium);
        var before = soft.Look()[0].Totals.Momentum - soft.Driven.Momentum - soft.Outside.Momentum;
        while (soft.Steps * soft.TimeStep < time)
            soft.Step();
        rigid.Run(soft.Steps * soft.TimeStep);
        var (mine, theirs) = (soft.Look()[0].Totals.Momentum * (1 / soft.Look()[0].Totals.Mass), rigid.Speed(0).Velocity);
        var drift = soft.Look()[0].Totals.Momentum - soft.Driven.Momentum - soft.Outside.Momentum - before;
        output.WriteLine($"{(gridded ? "格子" : "格子なし")}: 弾性体 {mine}、剛体 {theirs}、運動量のずれ {drift.Length / soft.Driven.Momentum.Length:P2}");
        Assert.InRange((mine - theirs).Length, 0, 0.05 * theirs.Length);
        Assert.InRange(drift.Length, 0, 0.02 * soft.Driven.Momentum.Length);
    }

    /// <summary>関節でつないだ振り子は、空気の中では揺れがだんだん小さくなり、真空では小さくならない。画面と学習の計算で同じ。</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_hinged_pendulum_is_damped_by_air(bool air)
    {
        var scene = Scene.CreateForViewing();
        Assert.Equal(MediumKind.Air, scene.Medium.Kind);
        var bob = SolidShape.Sphere(0.1);
        var (pivot, center) = (new Vector3D(0, 0, 3), new Vector3D(1, 0, 3));
        var body = new ContinuumBody(Scenarios.Steel with { Density = 0.05 / bob.Volume }, p => (p - center).Length < 0.1, center - Vector3D.One * 0.1, center + Vector3D.One * 0.1, _ => Vector3D.Zero)
        {
            Exact = (bob, new Pose(center, QuaternionD.Identity)),
        };
        using var batch = new RigidBatch<double, Fp64>(devices.AcceleratorFor(DeviceRole.Physics), 1, [body], gravity: new(0, 0, -g),
            joints: [new RigidJoint(JointKind.Hinge, RigidJoint.Space, 0, pivot, Vector3D.UnitY)], medium: air ? Medium.Air : Medium.Vacuum, kernel: true);
        var (first, last) = (0.0, 0.0);
        for (var i = 0; i < 240 * 8; i++)
        {
            batch.Step(1 / 240.0);
            if (i % 4 != 0)
                continue;
            batch.Wait();
            var x = Math.Abs(batch.Placement(0, 0).Transform(center).X);
            if (i < 480)
                first = Math.Max(first, x);
            else if (i >= 240 * 6)
                last = Math.Max(last, x);
        }
        output.WriteLine($"空気 {air}: 振れ幅 {first:F3} m → {last:F3} m");
        if (air)
            Assert.InRange(last, 0.2, first * 0.9);
        else
            Assert.InRange(last, first * 0.98, first * 1.02);
    }
}
