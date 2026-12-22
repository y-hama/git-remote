using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Micro;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>シーンの物質の波と、力の場。</summary>
public sealed class WaveWorldTests : IDisposable
{
    private const double nm = 1e-9, um = 1e-6, eV = 1.602176634e-19, hbar = 1.054571817e-34, electron = 9.1093837e-31;
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Scene scene = Scene.Create(SceneScale.Micro);

    public void Dispose() => devices.Dispose();

    private Guid Add(string[] traits, Pose pose, params (string Trait, string Key, PropertyValue Value)[] values)
    {
        var id = Guid.NewGuid();
        scene = SceneEditor.Apply(scene, new SceneEdit.Batch([new SceneEdit.AddObject(id, $"物体{scene.Nodes.Count}", null, [.. traits]), new SceneEdit.SetPose(id, pose),
            .. values.Select(v => new SceneEdit.SetProperty(id, v.Trait, v.Key, v.Value))])).Scene;
        return id;
    }

    private static Pose At(double x = 0, double y = 0, double z = 0) => new(new(x, y, z), QuaternionD.Identity);
    private static PropertyValue Real(double value) => new PropertyValue.Real(value);
    private static PropertyValue Vector(double x, double y, double z) => new PropertyValue.Vector(new(x, y, z));
    private static PropertyValue Text(string value) => new PropertyValue.Text(value);
    private void Box(double x, double y, double z, Pose? pose = null) => Add([TraitKeys.Container], pose ?? At(), ("container", "size", Vector(x, y, z)));
    private Guid Electron(Pose pose, Vector3D width, Vector3D velocity) =>
        Add([TraitKeys.Wave], pose, ("wave", "width", new PropertyValue.Vector(width)), ("wave", "velocity", new PropertyValue.Vector(velocity)));
    private IWorld World() => MicroWorld.Create(scene, devices.AcceleratorFor(DeviceRole.Physics), _ => null);

    private static WorldView Run(IWorld world, double time)
    {
        for (var i = 0; i < time / world.TimeStep; i++)
            world.Step();
        return world.Look();
    }

    /// <summary>細い管の中の電子が、薄い壁を通り抜ける割合。運動エネルギーより高い壁でも、厳密解のとおりに通り抜ける。</summary>
    [Fact]
    public void Electron_tunnels_through_a_wall_as_in_the_exact_solution()
    {
        const double speed = 6e5, width = 4 * nm, height = 1.2 * eV, thick = 0.4 * nm;
        Box(120 * nm, 0.3 * nm, 0.3 * nm);
        var id = Electron(At(-25 * nm), new(width, nm, nm), new(speed, 0, 0));
        Add([TraitKeys.Shape, TraitKeys.Potential], At(), ("shape", "kind", Text("box")), ("shape", "size", Vector(thick, nm, nm)), ("potential", "height", Real(height)));
        using var world = World();
        var wave = Run(world, 50 * nm / speed);
        var field = wave.Surfaces[id].Wave!;
        Assert.Equal((1, 1), (field.Y, field.Z));
        double Weight((float Re, float Im) v) => (double)v.Re * v.Re + (double)v.Im * v.Im;
        var passed = field.Values.Skip(field.X / 2).Sum(Weight) / field.Values.Sum(Weight);
        // ħ = m = 1、長さ 1 nm の単位に直す。
        var theory = WaveScenarios.Transmission(electron * speed / hbar * nm, height * electron * nm * nm / (hbar * hbar), thick / nm, width / nm);
        Assert.InRange(theory, 0.3, 0.7);
        Assert.InRange(passed - theory, -0.01, 0.01);
        Assert.InRange(wave.Total.EnergyError, -1e-3, 1e-3);
        Assert.InRange(wave.Total.MassError, -1e-3, 1e-3);
    }

    /// <summary>斜めに置いた容器の中の自由な電子は、初速度で進み、厳密解のとおりに広がる。</summary>
    [Fact]
    public void Free_electron_moves_and_spreads_in_a_tilted_container()
    {
        var tilt = QuaternionD.FromAxisAngle(new(0, 1, 0), 0.6);
        var along = tilt.Rotate(new(1, 0, 0));
        Box(50 * nm, 0.3 * nm, 0.3 * nm, new(new(3 * nm, 0, 0), tilt));
        var id = Electron(new(new Vector3D(3 * nm, 0, 0) - along * (8 * nm), QuaternionD.Identity), new(1.5 * nm, nm, nm), along * 5e5);
        using var world = World();
        var start = world.Look();
        var time = 24e-15;
        for (var i = 0; i < Math.Round(time / world.TimeStep); i++)
            world.Step();
        time = Math.Round(time / world.TimeStep) * world.TimeStep;
        var end = world.Look();
        Assert.InRange((end.Poses[id].Position - start.Poses[id].Position - along * (5e5 * time)).Length, 0, 0.05 * nm);
        Assert.InRange((end.Bodies[id].Velocity - along * 5e5).Length, 0, 500);
        var field = end.Surfaces[id].Wave!;
        var weights = field.Values.Select(v => (double)v.Re * v.Re + (double)v.Im * v.Im).ToArray();
        var step = field.Size.X / field.X;
        var mean = weights.Select((w, i) => w * i).Sum() / weights.Sum();
        var width = Math.Sqrt(weights.Select((w, i) => w * (i - mean) * (i - mean)).Sum() / weights.Sum()) * step;
        var exact = 1.5 * nm * Math.Sqrt(1 + Math.Pow(hbar * time / (2 * electron * 1.5 * nm * 1.5 * nm), 2));
        Assert.InRange(width / exact, 0.995, 1.005);
    }

    /// <summary>薄く閉じ込めた凝縮体の大きさは Thomas–Fermi の式に近く、止まったばねの中では静かに留まる。周りとやり取りしても、原子の数は変わらない。</summary>
    [Theory]
    [InlineData(0)]
    [InlineData(0.05)]
    public void Condensate_rests_in_its_trap(double damping)
    {
        const double frequency = 2 * Math.PI * 50, tight = 2 * Math.PI * 20_000, mass = 86.909181 * Substance.AtomicMass;
        Box(26 * um, 26 * um, 2 * um);
        var id = Add([TraitKeys.Wave], At(), ("wave", "kind", Text("condensate")), ("wave", "particle", Text("rubidium")), ("wave", "count", Real(2000)), ("wave", "damping", Real(damping)), ("wave", "temperature", Real(1e-11)));
        Add([TraitKeys.Potential], At(), ("potential", "kind", Text("trap")), ("potential", "frequency", Vector(frequency, frequency, tight)));
        using var world = World();
        double Radius(WorldView view)
        {
            var field = view.Surfaces[id].Wave!;
            Assert.Equal(1, field.Z);
            var (sum, square) = (0.0, 0.0);
            for (var i = 0; i < field.Values.Length; i++)
            {
                var w = (double)field.Values[i].Re * field.Values[i].Re + (double)field.Values[i].Im * field.Values[i].Im;
                var (x, y) = ((i % field.X - field.X / 2) * field.Size.X / field.X, (i / field.X - field.Y / 2) * field.Size.Y / field.Y);
                (sum, square) = (sum + w, square + w * (x * x + y * y));
            }
            // 逆さの放物線の形では、半径の2乗の平均は R²/3。
            return Math.Sqrt(3 * square / sum);
        }
        var before = world.Look();
        var length = Math.Sqrt(hbar / (mass * frequency));
        var strength = 2000 * Math.Sqrt(8 * Math.PI) * 5.3e-9 / Math.Sqrt(hbar / (mass * tight));
        Assert.InRange(Radius(before) / (length * Math.Pow(4 * strength / Math.PI, 0.25)), 0.98, 1.04);
        for (var i = 0; i < 600; i++)
            world.Step();
        var after = world.Look();
        Assert.InRange(Radius(after) / Radius(before), 0.99, 1.01);
        Assert.InRange((double)after.Total.Particles, 1980, 2020);
        Assert.InRange(after.Poses[id].Position.Length, 0, 0.05 * um);
        Assert.Equal(damping == 0, double.IsFinite(after.Total.EnergyError));
    }

    /// <summary>重なった2つの凝縮体は、間の散乱長が、それぞれの散乱長の幾何平均（5.15 nm）より長ければ分かれ、短ければ混ざったままになる。原子の数とエネルギーは変わらない。</summary>
    [Theory]
    [InlineData(7.5, 0, 0.6)]
    [InlineData(4.5, 0.9, 1)]
    public void Two_condensates_separate_only_above_the_threshold(double between, double least, double most)
    {
        Box(30 * um, 14 * um, 2 * um);
        Guid Cloud(double scattering) => Add([TraitKeys.Wave], At(), ("wave", "kind", Text("condensate")), ("wave", "particle", Text("rubidium")), ("wave", "count", Real(700)),
            ("wave", "scattering", Real(scattering * nm)), ("wave", "between", Real(between * nm)));
        Guid[] ids = [Cloud(5.3), Cloud(5.0)];
        Add([TraitKeys.Potential], At(), ("potential", "kind", Text("trap")), ("potential", "frequency", Vector(2 * Math.PI * 25, 2 * Math.PI * 60, 2 * Math.PI * 20_000)));
        using var world = World();
        double Overlap(WorldView view)
        {
            var (a, b) = (view.Surfaces[ids[0]].Wave!.Values, view.Surfaces[ids[1]].Wave!.Values);
            double Density((float Re, float Im) v) => (double)v.Re * v.Re + (double)v.Im * v.Im;
            double Sum((float, float)[] x, (float, float)[] y) => x.Zip(y, (v, w) => Density(v) * Density(w)).Sum();
            return Sum(a, b) / Math.Sqrt(Sum(a, a) * Sum(b, b));
        }
        Assert.InRange(Overlap(world.Look()), 0.999, 1.001);
        var end = Run(world, 0.022);
        Assert.InRange(Overlap(end), least, most);
        Assert.InRange(end.Total.EnergyError, -1e-4, 1e-4);
        Assert.All(ids, id => Assert.InRange(end.Bodies[id].Mass / (700 * 86.909181 * Substance.AtomicMass), 0.9999, 1.0001));
    }

    /// <summary>計算できない置き方は、理由を示して断る。</summary>
    [Fact]
    public void Unsupported_scenes_are_refused_with_a_reason()
    {
        var wave = Electron(At(), new(nm, nm, nm), default);
        Assert.Contains("容器", Assert.Throws<WorldException>(World).Error.Message.Ja);
        Box(500 * nm, 500 * nm, 500 * nm);
        Assert.Contains("格子", Assert.Throws<WorldException>(World).Error.Message.Ja);
        Add([TraitKeys.Shape, TraitKeys.Particles], At(100 * nm));
        Assert.Contains("粒子集団", Assert.Throws<WorldException>(World).Error.Message.Ja);
    }
}
