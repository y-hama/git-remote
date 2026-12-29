using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>関節や支点のある物と水。剛体は、学習と同じ <see cref="ScreenBatch"/> で動かす。</summary>
public sealed class WaterJointTests : IDisposable
{
    private const double gravity = 9.81, step = 0.005;
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private static ContinuumBody Body(SolidShape shape, Vector3D at, double density, Vector3D velocity = default)
    {
        var (pose, reach) = (new Pose(at, QuaternionD.Identity), Vector3D.One * shape.Radius);
        return new(Scenarios.Steel with { Density = density }, p => shape.Look(pose.Inverse().Transform(p)).Distance < 0, at - reach, at + reach, _ => velocity) { Exact = (shape, pose) };
    }

    private (WaterSolver<float, Fp32> Water, RigidWaterBodies Bodies) Couple(ScreenBatch solids, ContinuumBody[] bodies, int cells, FluidEdge edge, Vector3D down, Vector3D flow)
    {
        var immersed = new RigidWaterBodies(solids, [.. Enumerable.Range(0, bodies.Length).Select(i => new[] { i })], [.. bodies.Select(b => (b.Min, b.Max))], down, Vector3D.Zero, Vector3D.One);
        var grid = new FluidGrid(cells, cells, cells, 1.0 / cells, edge, edge, edge);
        // 流れの中の箱は、粘性で流れに引かれる。振り子は、理論と比べるために粘性を無くす。
        var viscosity = edge == FluidEdge.Periodic ? 50 : 0;
        return (new(devices.AcceleratorFor(DeviceRole.Physics), grid, FluidMaterial.Water with { Viscosity = viscosity }, _ => 1, _ => flow, down, immersed), immersed);
    }

    /// <summary>
    /// 水の中の振り子は、浮力の分だけ戻す力が弱く、まわりの水（押しのけた水の半分の質量）の分だけ重い。
    /// その周期の半分で、反対側の端に着く。
    /// </summary>
    [Fact]
    public void Pendulum_under_water_swings_with_the_period_of_buoyancy_and_added_mass()
    {
        const double radius = 0.1, length = 0.25, density = 2000, swung = 0.2;
        var pivot = new Vector3D(0.5, 0.5, 0.7);
        ContinuumBody[] bodies = [Body(SolidShape.Sphere(radius), pivot + new Vector3D(Math.Sin(swung), 0, -Math.Cos(swung)) * length, density) with { Pivot = pivot }];
        using var solids = new ScreenBatch(bodies, [0], new(0, 0, -gravity), []);
        var (water, immersed) = Couple(solids, bodies, 24, FluidEdge.Wall, new(0, 0, -gravity), default);
        using var _ = water;
        Assert.True(immersed.Linked);

        double Angle()
        {
            var arm = solids.Placement(0).Transform(bodies[0].Exact!.Value.Pose.Position) - pivot;
            return Math.Atan2(arm.X, -arm.Z);
        }
        // 水と物の運動エネルギーと、浮力を差し引いた重さの位置エネルギー。
        double Energy() => water.Totals()[0].KineticEnergy + solids.Totals()[0].KineticEnergy - (density - 1000) * bodies[0].Exact!.Value.Shape.Volume * gravity * length * Math.Cos(Angle());
        var (first, highest) = (Energy(), double.NegativeInfinity);
        var potential = -first;
        var (lowest, when) = (Angle(), 0.0);
        while (water.Time < 1.1)
        {
            water.Step();
            // 初めの刻みは、水の圧力がまだ無いので除く。
            if (water.Time > 0.1)
                highest = Math.Max(highest, Energy());
            if (Angle() < lowest)
                (lowest, when) = (Angle(), water.Time);
        }

        var (inertia, added) = (density * (length * length + 0.4 * radius * radius), 1000 * 0.5 * length * length);
        var half = Math.PI * Math.Sqrt((inertia + added) / ((density - 1000) * gravity * length));
        Assert.InRange(when / half, 0.95, 1.05);
        // 水が運動を受け取るので、反対側の端は、放した高さより高くならない。
        Assert.InRange(-lowest / swung, 0.8, 1.0);
        // エネルギーは、振れの位置エネルギーの差の 8% より多くは増えない（粗い格子の測定で、最大 5%）。
        Assert.InRange((highest - first) / (potential * (1 - Math.Cos(swung))), double.NegativeInfinity, 0.08);
    }

    /// <summary>関節でつないだ2つの箱を流れの中に放すと、水と箱を合わせた運動量は変わらず、箱は流れに乗る。</summary>
    [Fact]
    public void Hinged_boxes_carried_by_a_flow_keep_the_total_momentum()
    {
        const double speed = 0.5;
        var box = SolidShape.Box(new(0.1, 0.06, 0.06));
        ContinuumBody[] bodies = [Body(box, new(0.39, 0.5, 0.5), 1000), Body(box, new(0.61, 0.5, 0.5), 1000)];
        using var solids = new ScreenBatch(bodies, [0, 1], Vector3D.Zero, [new(JointKind.Hinge, 0, 1, new(0.5, 0.5, 0.5), Vector3D.UnitY)]);
        var (water, immersed) = Couple(solids, bodies, 16, FluidEdge.Periodic, Vector3D.Zero, new(speed, 0, 0));
        using var _ = water;

        double Total() => water.Totals()[0].Momentum.X + solids.Totals().Sum(t => t.Momentum.X);
        double Energy() => water.Totals()[0].KineticEnergy + solids.Totals().Sum(t => t.KineticEnergy);
        var (start, energy) = (Total(), Energy());
        while (water.Time < 0.6)
            water.Step();
        Assert.InRange(Energy() / energy, 0.5, 1.0001);

        Assert.InRange(Total() / start - 1, -0.02, 0.02);
        Assert.All(Enumerable.Range(0, 2), i => Assert.InRange(solids.Speed(i).Velocity.X / speed, 0.8, 1.2));
        Assert.InRange(immersed.Given.Momentum.X - solids.Totals().Sum(t => t.Momentum.X), -1e-6, 1e-6);
    }
}
