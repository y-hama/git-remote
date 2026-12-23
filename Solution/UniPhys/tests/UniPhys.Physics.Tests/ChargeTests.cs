using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Fields;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>電気と磁気の力が、弾性体にも剛体と同じように働くか（docs/specification/13_fields.md）。</summary>
public sealed class ChargeTests : IDisposable
{
    private const double k = 1 / (4 * Math.PI * Electromagnetism.Permittivity);
    private static readonly WorldDetail Coarse = new(4, 60_000);
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Scene scene = Scene.Create(SceneScale.Normal);

    public void Dispose() => devices.Dispose();

    private SceneWorld World(bool mpm = false) => new(scene, devices.AcceleratorFor(DeviceRole.Physics), _ => null, Coarse,
        mpm ? (a, bodies, spins, h, outlines, g, solids) => new MpmField(a, bodies, spins, h, outlines, g, solids) : null);

    private Guid Add(string kind, Vector3D position, string model, double charge, double radius = 0.05, double height = 0.1, string? role = null, double tilt = 0, params (string Trait, string Key, double Value)[] values)
    {
        var id = Guid.NewGuid();
        SceneEdit Set(string trait, string key, PropertyValue value) => new SceneEdit.SetProperty(id, trait, key, value);
        scene = SceneEditor.Apply(scene, new SceneEdit.Batch([
            new SceneEdit.AddObject(id, kind + scene.Nodes.Count, null, role is null ? [TraitKeys.Shape, TraitKeys.Dynamics] : [TraitKeys.Shape, TraitKeys.Dynamics, TraitKeys.Electromagnetism]),
            new SceneEdit.SetPose(id, new(position, QuaternionD.FromEuler(new(0, tilt, 0)))),
            Set(TraitKeys.Shape, "kind", new PropertyValue.Text(kind)), Set(TraitKeys.Shape, "radius", new PropertyValue.Real(radius)), Set(TraitKeys.Shape, "height", new PropertyValue.Real(height)),
            Set(TraitKeys.Dynamics, "model", new PropertyValue.Text(model)), Set(TraitKeys.Dynamics, "charge", new PropertyValue.Real(charge)),
            .. role is null ? Array.Empty<SceneEdit>() : [Set(TraitKeys.Electromagnetism, "role", new PropertyValue.Text(role))],
            .. values.Select(v => Set(v.Trait, v.Key, new PropertyValue.Real(v.Value)))])).Scene;
        return id;
    }

    private static double Apart(WorldView v, Guid a, Guid b) => (v.Poses[b].Position - v.Poses[a].Position).Length;

    /// <summary>帯電した2つの球は、材質によらず、電荷と質量だけで決まる速さで近づくか離れる。</summary>
    [Theory]
    [InlineData("rigid", "rigid", -1, false)]
    [InlineData("elastic", "elastic", -1, false)]
    [InlineData("elastic", "rigid", -1, false)]
    [InlineData("elastic", "elastic", 1, false)]
    [InlineData("elastic", "fixed", -1, false)]
    [InlineData("elastic", "elastic", -1, true)]
    public void Charged_bodies_move_the_same_whatever_they_are_made_of(string first, string second, int sign, bool mpm)
    {
        const double q = 1e-6, start = 0.4;
        var a = Add("sphere", Vector3D.Zero, first, q);
        var b = Add("sphere", new(start, 0, 0), second, sign * q);
        using var world = World(mpm);
        var steps = 0;
        while (sign < 0 ? Apart(world.Look(), a, b) > 0.25 : Apart(world.Look(), a, b) < 0.6)
        {
            world.Step();
            Assert.True(++steps < 200_000 && world.Halt is null);
        }
        var v = world.Look();
        var lightness = 1 / v.Bodies[a].Mass + (second == "fixed" ? 0 : 1 / v.Bodies[b].Mass);
        var expected = Math.Sqrt(2 * lightness * -sign * k * q * q * (1 / Apart(v, a, b) - 1 / start));
        Assert.Equal(1, (v.Bodies[a].Velocity - v.Bodies[b].Velocity).Length / expected, 2e-3);
        Assert.InRange(v.Total.EnergyError, -2e-3, 2e-3);
        Assert.InRange(v.Total.MomentumError, 0, 1e-3);
        Assert.Contains(v.Approximations, p => p.Target.En.StartsWith("Charged bodies"));
    }

    /// <summary>斜めに置いた帯電した棒は、弾性体でも剛体でも、同じ速さで向きを変える。</summary>
    [Fact]
    public void A_charged_rod_turns_as_if_rigid()
    {
        double Spin(string model)
        {
            scene = Scene.Create(SceneScale.Normal);
            var rod = Add("cylinder", Vector3D.Zero, model, 3e-6, 0.02, 0.16, tilt: Math.PI / 4);
            Add("sphere", new(0.4, 0, 0), "fixed", -3e-6);
            using var world = World();
            for (var t = 0.0; t < 0.012 - world.TimeStep / 2; t += world.TimeStep)
                world.Step();
            return world.Look().Bodies[rod].AngularVelocity.Y;
        }
        var hard = Spin("rigid");
        Assert.True(Math.Abs(hard) > 1e-3, $"{hard}");
        Assert.InRange(Spin("elastic") / hard, 0.95, 1.05);
    }

    /// <summary>ゴムの磁石も、剛体の磁石と同じように引き合う。</summary>
    [Theory]
    [InlineData("elastic", "elastic", "rigid")]
    [InlineData("elastic", "rigid", "rigid")]
    [InlineData("elastic", "fixed", "fixed")]
    public void Elastic_magnets_attract_like_rigid_ones(string first, string second, string reference)
    {
        const int frames = 5;
        (double Moved, double Speed, WorldReport Total) Run(string first, string second)
        {
            scene = Scene.Create(SceneScale.Normal);
            (string, string, double)[] rubber = [("dynamics", "density", 3700), ("electromagnetism", "remanence", 0.4)];
            var a = Add("cylinder", Vector3D.Zero, first, 0, 0.01, 0.01, "magnet", values: rubber);
            var b = Add("cylinder", new(0, 0, 0.04), second, 0, 0.01, 0.01, "magnet", values: rubber);
            using var world = World();
            for (var i = 0; i < Math.Round(frames * SimulationSession.IdleTimeStep / world.TimeStep); i++)
                world.Step();
            var v = world.Look();
            return (0.04 - Apart(v, a, b), (v.Bodies[a].Velocity - v.Bodies[b].Velocity).Length, v.Total);
        }
        var (hard, soft) = (Run("rigid", reference), Run(first, second));
        Assert.InRange(hard.Moved, 5e-4, 0.02);
        Assert.InRange(soft.Moved / hard.Moved, 0.98, 1.02);
        Assert.InRange(soft.Speed / hard.Speed, 0.98, 1.02);
        Assert.InRange(soft.Total.EnergyError, -0.01, 0.01);
        Assert.InRange(soft.Total.MomentumError, 0, 5e-3);
    }

    /// <summary>電子は、帯電した球のまわりを、式のとおりの速さで回る。</summary>
    [Fact]
    public void An_electron_circles_a_charged_sphere()
    {
        const double q = 1e-10, r = 0.2, mass = 9.1093837139e-31, e = 1.602176634e-19;
        Add("sphere", Vector3D.Zero, "fixed", q);
        var speed = Math.Sqrt(k * q * e / (mass * r));
        var id = Guid.NewGuid();
        scene = SceneEditor.Apply(scene, new SceneEdit.Batch([new SceneEdit.AddObject(id, "電子", null, [TraitKeys.Shape, TraitKeys.Electromagnetism]), new SceneEdit.SetPose(id, new(new(r, 0, 0), QuaternionD.Identity)),
            new SceneEdit.SetProperty(id, TraitKeys.Shape, "radius", new PropertyValue.Real(0.001)), new SceneEdit.SetProperty(id, TraitKeys.Electromagnetism, "role", new PropertyValue.Text("particle")),
            new SceneEdit.SetProperty(id, TraitKeys.Electromagnetism, "velocity", new PropertyValue.Vector(new(0, speed, 0)))])).Scene;
        using var world = new ChargeWorld(scene, _ => null);
        var steps = (int)Math.Round(2 * Math.PI * r / speed / world.TimeStep);
        for (var i = 0; i < steps; i++)
        {
            world.Step();
            Assert.InRange(world.Look().Poses[id].Position.Length / r, 0.999, 1.001);
        }
        Assert.InRange((world.Look().Poses[id].Position - new Vector3D(r, 0, 0)).Length / r, 0, 0.05);
        Assert.InRange(world.Look().Total.EnergyError, -1e-3, 1e-3);
    }
}
