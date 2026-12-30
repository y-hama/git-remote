using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>網目の弾性体どうしの接触。</summary>
public class FemContactTests
{
    private static ContinuumBody Ball(Vector3D center, double r, double density, Vector3D velocity)
    {
        var shape = SolidShape.Sphere(r);
        var pose = new Pose(center, QuaternionD.Identity);
        return new(new ElasticMaterial(density, 4e5, 0.4), p => (p - center).Length < r, center - Vector3D.One * r, center + Vector3D.One * r, _ => velocity) { Exact = (shape, pose), Contact = new(0.3) };
    }

    /// <summary>重さの違う球が正面からぶつかると、運動量を保って跳ね返り、エネルギーは増えない。</summary>
    [Fact]
    public void Two_balls_bounce_apart_keeping_momentum()
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        ContinuumBody[] bodies = [Ball(new(-0.06, 0, 0), 0.05, 1000, new(1, 0, 0)), Ball(new(0.06, 0.01, 0), 0.05, 2000, new(-0.5, 0, 0))];
        using var field = FemField.TryCreate(devices.AcceleratorFor(DeviceRole.Physics), bodies, 0.0125, null, default, null)!;
        var before = field.Look();
        var momentum = before[0].Totals.Momentum + before[1].Totals.Momentum;
        var energy = before.Sum(s => s.Totals.KineticEnergy + s.Totals.ElasticEnergy);
        var steps = 0;
        while (field.Velocity(0).X > 0 && steps++ < 1500 && !field.Failed)
            field.Step();
        for (var i = 0; i < 100; i++)
            field.Step();
        var after = field.Look();
        Assert.False(field.Failed);
        Assert.True((after[0].Totals.Momentum + after[1].Totals.Momentum - momentum).Length < 1e-4 * before[0].Totals.Momentum.Length);
        // 弾性球の衝突の理論では、軽い方は -1.0 m/s、重い方は +0.5 m/s に近づく（中心がずれた分と、残る振動の分だけ小さい）。
        Assert.InRange(field.Velocity(0).X, -1.05, -0.8);
        Assert.InRange(field.Velocity(1).X, 0.4, 0.55);
        var end = after.Sum(s => s.Totals.KineticEnergy + s.Totals.ElasticEnergy) + field.Heat;
        Assert.InRange(end / energy, 0.95, 1.06);
    }

    /// <summary>網目で解くシーンでは、接触のエネルギーの誤差を「近似」に示す。</summary>
    [Fact]
    public void A_meshed_scene_shows_its_contact_error()
    {
        var folder = new DirectoryInfo(AppContext.BaseDirectory);
        while (!Directory.Exists(Path.Combine(folder.FullName, "scenes")))
            folder = folder.Parent!;
        var scene = SceneSerializer.Load(Path.Combine(folder.FullName, "scenes", "m2-rubber.uniphys.json"), out _);
        using var devices = new ComputeDevices(cpuOnly: true);
        using var world = new SceneWorld(scene, devices.AcceleratorFor(DeviceRole.Physics), _ => null);
        world.Step();
        var shown = Assert.Single(world.Look().Approximations, a => a.Target.En == "Contact of meshed elastic bodies");
        Assert.Equal(0.02, shown.Bound);
    }

    /// <summary>接触し続けて押し合っても、接触はエネルギーを作らない。</summary>
    [Fact]
    public void Touching_bodies_never_gain_energy()
    {
        using var devices = new ComputeDevices(cpuOnly: true);
        ContinuumBody[] bodies = [Ball(new(-0.052, 0, 0), 0.05, 1000, new(0.6, 0.2, 0)), Ball(new(0.052, 0.02, 0), 0.05, 1000, new(-0.6, -0.2, 0))];
        using var field = FemField.TryCreate(devices.AcceleratorFor(DeviceRole.Physics), bodies, 0.0125, null, default, null)!;
        double Total() => field.Look().Sum(s => s.Totals.KineticEnergy + s.Totals.ElasticEnergy) + field.Heat;
        var start = Total();
        for (var i = 0; i < 200; i++)
        {
            field.Step();
            // 押し合っている間は、ばねに蓄えた分だけ小さく見える。
            if (i % 20 == 19)
                Assert.True(Total() < 1.005 * start, $"{Total() / start}");
        }
        Assert.False(field.Failed);
        // 離れた後は、初めの量に戻る。
        Assert.InRange(Total() / start, 0.98, 1.005);
    }
}
