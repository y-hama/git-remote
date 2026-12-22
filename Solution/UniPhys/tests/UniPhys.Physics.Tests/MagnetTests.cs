using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Tests;

/// <summary>シーンに置いた磁石とコイル。</summary>
public sealed class MagnetTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Scene scene = Scene.Create(SceneScale.Normal);

    public void Dispose() => devices.Dispose();

    private void Edit(params SceneEdit[] edits) => scene = SceneEditor.Apply(scene, new SceneEdit.Batch([.. edits])).Scene;

    private Guid Add(string role, Vector3D position, string model, params (string Trait, string Key, double Value)[] values)
    {
        var id = Guid.NewGuid();
        var magnet = role == "magnet";
        Edit(new SceneEdit.AddObject(id, role, null, [TraitKeys.Shape, TraitKeys.Dynamics, TraitKeys.Electromagnetism]), new SceneEdit.SetPose(id, new(position, QuaternionD.Identity)),
            new SceneEdit.SetProperty(id, TraitKeys.Shape, "kind", new PropertyValue.Text(magnet ? "cylinder" : "torus")), new SceneEdit.SetProperty(id, TraitKeys.Dynamics, "model", new PropertyValue.Text(model)),
            new SceneEdit.SetProperty(id, TraitKeys.Electromagnetism, "role", new PropertyValue.Text(role)));
        (string, string, double)[] shape = magnet ? [("shape", "radius", 0.005), ("shape", "height", 0.01), ("dynamics", "density", 7500)] : [("shape", "minorRadius", 0.001), ("shape", "majorRadius", 0.007), ("dynamics", "density", 8960)];
        foreach (var (trait, key, value) in shape.Concat(values))
            Edit(new SceneEdit.SetProperty(id, trait, key, new PropertyValue.Real(value)));
        return id;
    }

    private SceneWorld World() => new(scene, devices.AcceleratorFor(DeviceRole.Physics), _ => null);

    /// <summary>離れた磁石は、双極子どうしの力で引き合う。運動量、角運動量、エネルギーは変わらない。</summary>
    [Fact]
    public void Two_free_magnets_attract_as_dipoles_and_conserve_everything()
    {
        var lower = Add("magnet", Vector3D.Zero, "rigid");
        var upper = Add("magnet", new(0.004, 0, 0.05), "rigid", ("dynamics", "restitution", 0));
        using var world = World();
        world.Step();
        var first = world.Look();
        var moment = 1.2 / Electromagnetism.Permeability * Math.PI * 25e-6 * 0.01;
        double r2 = 0.05 * 0.05 + 0.004 * 0.004, cos2 = 0.05 * 0.05 / r2;
        // 平行な双極子の、結ぶ線の向きの力。z の成分は 3μ₀m²(3 − 5cos²θ)cosθ/(4πr⁴)。
        var pull = 3 * Electromagnetism.Permeability * moment * moment * (3 - 5 * cos2) * Math.Sqrt(cos2) / (4 * Math.PI * r2 * r2);
        Assert.InRange(first.Bodies[upper].Velocity.Z / (pull / first.Bodies[upper].Mass * world.TimeStep), 0.95, 1.05);
        var time = 1;
        while (world.Look().Poses[upper].Position.Z - world.Look().Poses[lower].Position.Z > 0.02 && time++ < 240)
            world.Step();
        var end = world.Look();
        Assert.InRange(time, 2, 239);
        Assert.True(end.Total.KineticEnergy > 0);
        Assert.InRange(end.Total.EnergyError, -1e-3, 1e-3);
        Assert.InRange((end.Bodies[lower].Velocity + end.Bodies[upper].Velocity).Length / end.Bodies[upper].Velocity.Length, 0, 1e-6);
        Assert.InRange(end.Total.AngularMomentumError, 0, 1e-3);
    }

    /// <summary>固定した銅の輪を通って落ちる磁石は遅くなり、失った分が輪の熱になる。</summary>
    [Fact]
    public void Falling_magnet_warms_the_ring_by_what_it_loses()
    {
        Edit(new SceneEdit.SetGravity(new(0, 0, -9.80665)));
        var ring = Add("coil", Vector3D.Zero, "fixed");
        var magnet = Add("magnet", new(0, 0, 0.03), "rigid");
        using var world = World();
        double time = 0, current = 0, voltage = 0;
        while (world.Look().Poses[magnet].Position.Z > -0.03 && time < 1)
        {
            world.Step();
            time += world.TimeStep;
            var c = world.Look().Bodies[ring].Circuit!.Value;
            (current, voltage) = (Math.Max(current, Math.Abs(c.Current)), Math.Max(voltage, Math.Abs(c.Voltage)));
        }
        var end = world.Look();
        Assert.InRange(time / Math.Sqrt(2 * 0.06 / 9.80665), 1.1, 1.2);
        Assert.InRange(current, 10, 1000);
        Assert.InRange(voltage, 1e-4, 1);
        Assert.True(end.Total.Heat > 0);
        Assert.InRange(end.Total.EnergyError, -1e-3, 1e-3);
        Assert.InRange(end.Total.MomentumError, 0, 1e-6);
        Assert.Contains(end.Approximations, a => a.Target.En.StartsWith("Magnets (1)"));
    }

    /// <summary>電池をつないだコイルは電磁石になり、電流は V/R に近づく。支点で留めた磁石は、その場の向きへ回る。</summary>
    [Fact]
    public void Powered_coil_turns_a_magnet_on_a_pivot()
    {
        var coil = Add("coil", Vector3D.Zero, "fixed", ("electromagnetism", "turns", 100), ("electromagnetism", "voltage", 0.5));
        var needle = Add("magnet", new(0, 0, 0.03), "rigid");
        Edit(new SceneEdit.SetPose(needle, new(new(0, 0, 0.03), QuaternionD.FromAxisAngle(Vector3D.UnitY, 1.2))), new SceneEdit.SetProperty(needle, TraitKeys.Dynamics, "support", new PropertyValue.Text("pivot")));
        using var world = World();
        var most = 1.2;
        for (var i = 0; i < 60; i++)
        {
            world.Step();
            most = Math.Min(most, Math.Acos(Math.Clamp(world.Look().Poses[needle].Rotation.Rotate(Vector3D.UnitZ).Z, -1, 1)));
        }
        var end = world.Look();
        // R = N² × 抵抗率 × 長さ ÷ 断面積。
        var resistance = 1e4 * 1.68e-8 * 2 * 0.007 / 1e-6;
        Assert.InRange(end.Bodies[coil].Circuit!.Value.Current / (0.5 / resistance), 0.8, 1.2);
        Assert.InRange(most, 0, 1.0);
        Assert.InRange(end.Total.EnergyError, -2e-3, 2e-3);
        Assert.InRange(end.Total.AngularMomentumError, 0, 1e-3);
    }

    /// <summary>抵抗の無い輪の上では、磁石が浮いて跳ね返る。</summary>
    [Fact]
    public void Superconducting_ring_pushes_a_magnet_back()
    {
        Edit(new SceneEdit.SetGravity(new(0, 0, -9.80665)));
        Add("coil", Vector3D.Zero, "fixed", ("electromagnetism", "resistivity", 0));
        var magnet = Add("magnet", new(0, 0, 0.03), "rigid");
        using var world = World();
        double low = 1, back = 0;
        for (var i = 0; i < 72; i++)
        {
            world.Step();
            var z = world.Look().Poses[magnet].Position.Z;
            (low, back) = (Math.Min(low, z), z > low ? Math.Max(back, z) : back);
        }
        Assert.InRange(low, 0.003, 0.028);
        Assert.InRange(back, 0.0295, 0.0301);
        Assert.InRange(world.Look().Total.EnergyError, -1e-3, 1e-3);
    }

    [Fact]
    public void Shapes_without_an_exact_field_are_refused()
    {
        var magnet = Add("magnet", Vector3D.Zero, "rigid");
        Edit(new SceneEdit.SetProperty(magnet, TraitKeys.Shape, "kind", new PropertyValue.Text("box")));
        Assert.Contains("円柱", Assert.Throws<WorldException>(World).Error.Message.Ja);
        Edit(new SceneEdit.SetProperty(magnet, TraitKeys.Shape, "kind", new PropertyValue.Text("cylinder")), new SceneEdit.RemoveTrait(magnet, TraitKeys.Dynamics));
        Assert.Contains("力学", Assert.Throws<WorldException>(World).Error.Message.Ja);
    }
}
