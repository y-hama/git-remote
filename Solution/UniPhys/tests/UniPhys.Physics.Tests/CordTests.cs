using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>ひも（<see cref="CordField"/>）を、弦と梁の理論と比べる。</summary>
public sealed class CordTests(Xunit.Abstractions.ITestOutputHelper output)
{
    /// <summary>両端をつまむ小さい球。速さを与えて動かせる。</summary>
    private sealed class Pins(params Vector3D[] at) : IObstacles
    {
        private readonly Vector3D[] places = [.. at], speeds = new Vector3D[at.Length];
        public IReadOnlyList<ObstacleForm> Forms { get; } = [.. at.Select(_ => new ObstacleForm(SolidKind.Sphere, new(0.002, 0, 0), 0.002, new(0, 0)))];
        public void Move(int index, Vector3D velocity) => speeds[index] = velocity;
        public ObstacleState State(int index) => new(new(places[index], QuaternionD.Identity), speeds[index], Vector3D.Zero);
        public void Push(int index, Vector3D impulse, Vector3D at, Vector3D turn) { }
        public void Advance(double time)
        {
            for (var i = 0; i < places.Length; i++)
                places[i] += speeds[i] * time;
        }
    }

    private const double Density = 1100, Radius = 0.004, Length = 1;

    private static Cord Line(double young, int count = 40) =>
        new([.. Enumerable.Range(0, count + 1).Select(i => new Vector3D(Length * i / count, 0, 0))], Radius, Density, young, Vector3D.Zero, 0.5);

    private static CordField Held(double young, Vector3D gravity, out Pins pins, int count = 40)
    {
        pins = new(new(0, 0, 0), new(Length, 0, 0));
        return new([Line(young, count)], gravity, 0, Vector3D.Zero, pins, [false, false]);
    }

    /// <summary>中央の節点が上下に往復する周期を、下から上へ横切る時刻で測る。</summary>
    private static double Period(CordField field, double limit)
    {
        var crossings = new List<double>();
        var (time, last) = (0.0, 0.0);
        var h = field.TimeStep;
        var middle = field.Nodes(0).Count / 2;
        while (crossings.Count < 5 && time < limit)
        {
            field.Advance(h, field.Exchange < double.PositiveInfinity ? _ => { } : null);
            time += h;
            var z = field.Nodes(0)[middle].Z;
            if (last < 0 && z >= 0)
                crossings.Add(time - h * z / (z - last));
            last = z;
        }
        return (crossings[^1] - crossings[0]) / (crossings.Count - 1);
    }

    private static void Pluck(CordField field, double speed) =>
        field.Kick([.. field.Read().Select(p => new Vector3D(0, 0, speed * Math.Sin(Math.PI * p.Position.X / field.Nodes(0)[^1].X)))]);

    [Fact]
    public void Taut_string_vibrates_at_the_theoretical_frequency()
    {
        const double young = 5e6, strain = 0.05;
        var field = Held(young, Vector3D.Zero, out var pins);
        // 端をゆっくり引いて、5% 伸ばす。
        const double pull = 0.5;
        pins.Move(1, new(pull, 0, 0));
        for (var t = 0.0; t < strain * Length / pull - 1e-9; t += 1e-3)
        {
            field.Advance(1e-3, null);
            pins.Advance(1e-3);
        }
        pins.Move(1, Vector3D.Zero);
        // 引いた時の波を、節点の速さを少しずつ減らして止める。
        for (var k = 0; k < 400; k++)
        {
            field.Kick([.. field.Read().Select(p => p.Velocity * -0.05)]);
            field.Advance(2e-3, null);
        }
        var length = field.Nodes(0)[^1].X;
        var area = Math.PI * Radius * Radius;
        var tension = young * area * (length / Length - 1);
        var perLength = Density * area * Length / length;
        // 張った弦の基本振動。曲げの硬さの分は、(π r / 2L)² E / 張力の応力 の半分だけ速くする。
        var bending = 1 + young * Math.Pow(Math.PI * Radius / (2 * length), 2) / (tension / area);
        var expected = 2 * length / Math.Sqrt(tension / perLength) / Math.Sqrt(bending);
        Pluck(field, 0.05);
        var period = Period(field, 10 * expected);
        output.WriteLine($"長さ {length:F4} m、張力 {tension:F3} N、周期 {period * 1000:F3} ms、理論 {expected * 1000:F3} ms（{period / expected - 1:P2}）");
        Assert.InRange(period / expected, 0.99, 1.01);
    }

    [Theory]
    [InlineData(20)]
    [InlineData(40)]
    public void Stiff_rod_on_two_pins_bends_at_the_theoretical_frequency(int count)
    {
        const double young = 2e9;
        var field = Held(young, Vector3D.Zero, out _, count);
        // 両端を支えた梁の基本振動 ω = (π/L)² √(EI / ρA)。
        var expected = 2 * Math.PI / (Math.Pow(Math.PI / Length, 2) * Math.Sqrt(young * Radius * Radius / 4 / Density));
        // 振れは太さより十分小さくする（大きいと、伸びで硬くなる）。
        Pluck(field, 0.02 * Radius * 2 * Math.PI / expected);
        var period = Period(field, 10 * expected);
        output.WriteLine($"区間 {count}: 周期 {period * 1000:F2} ms、理論 {expected * 1000:F2} ms（{period / expected - 1:P2}）");
        Assert.InRange(period / expected, 0.99, 1.01);
    }

    [Fact]
    public void Sag_of_a_slack_cord_matches_the_elastic_cable()
    {
        const double young = 2e6, gravity = 9.80665;
        var field = Held(young, new(0, 0, -gravity), out _);
        for (var k = 0; k < 1500; k++)
        {
            field.Kick([.. field.Read().Select(p => p.Velocity * -0.02)]);
            field.Advance(2e-3, null);
        }
        var area = Math.PI * Radius * Radius;
        // 放物線で近似した伸びる綱: δ³ = 3 q L⁴ / (64 EA)。
        var expected = Math.Cbrt(3 * Density * area * gravity * Math.Pow(Length, 4) / (64 * young * area));
        var sag = -field.Nodes(0)[field.Nodes(0).Count / 2].Z;
        output.WriteLine($"垂れ {sag * 1000:F1} mm、理論 {expected * 1000:F1} mm（{sag / expected - 1:P2}）");
        Assert.InRange(sag / expected, 0.97, 1.03);
    }

    [Fact]
    public void Free_cord_keeps_momentum_and_energy()
    {
        var cord = Line(1e7);
        var nodes = cord.Nodes.Select(p => p + new Vector3D(0, 0, 0)).ToArray();
        var field = new CordField([cord with { Nodes = nodes }], Vector3D.Zero, 0, Vector3D.Zero, null, []);
        field.Kick([.. field.Read().Select(p => new Vector3D(Math.Cos(7 * p.Position.X), Math.Sin(5 * p.Position.X), Math.Sin(9 * p.Position.X)) * 2)]);
        var before = field.Totals(0);
        field.Advance(0.3, null);
        var after = field.Totals(0);
        output.WriteLine($"エネルギー {before.Energy:F5} → {after.Energy:F5} J（{after.Energy / before.Energy - 1:P3}）、曲げ伸び {after.ElasticEnergy:F5} J");
        Assert.InRange(after.Energy / before.Energy, 0.995, 1.005);
        Assert.True((after.Momentum - before.Momentum).Length < 1e-9);
        Assert.True((after.AngularMomentum - before.AngularMomentum).Length < 1e-3 * before.AngularMomentum.Length + 1e-9);
    }
}

/// <summary>シーンの中のひも: 剛体の球を受け止め、棒に掛かる。</summary>
public sealed class CordSceneTests(Xunit.Abstractions.ITestOutputHelper output)
{
    [Fact]
    public void Cords_catch_a_ball_and_drape_over_a_bar()
    {
        var root = AppContext.BaseDirectory;
        while (!File.Exists(Path.Combine(root, "UniPhys.slnx")))
            root = Path.GetDirectoryName(root)!;
        using var devices = new UniPhys.Compute.ComputeDevices(cpuOnly: true);
        var scene = SceneSerializer.Load(Path.Combine(root, "scenes", "m2-cord.uniphys.json"), out _);
        using var world = new SceneWorld(scene, devices.AcceleratorFor(UniPhys.Compute.DeviceRole.Physics), _ => null);
        var ball = scene.Nodes.Values.First(n => n.Name == "球").Id;
        var lowest = double.PositiveInfinity;
        for (var t = 0.0; t < 0.6; t += world.TimeStep)
        {
            world.Step();
            lowest = Math.Min(lowest, world.Look().Poses[ball].Position.Z);
        }
        var view = world.Look();
        output.WriteLine($"球の最も低い高さ {lowest:F3} m、エネルギーのずれ {view.Total.EnergyError:P2}");
        Assert.Null(world.Halt);
        // 床（z = 0）まで落ちず、綱（高さ 0.49 m）がたわんで受け止める。
        Assert.InRange(lowest, 0.3, 0.5);
        Assert.InRange(view.Total.EnergyError, 0, 0.05);
    }
}
