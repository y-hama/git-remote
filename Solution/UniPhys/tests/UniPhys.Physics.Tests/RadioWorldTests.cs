using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Tests;

/// <summary>シーンに置いたアンテナから出る電波。</summary>
public sealed class RadioWorldTests : IDisposable
{
    /// <summary>周波数 1 GHz の波長。</summary>
    private const double wave = Electromagnetism.LightSpeed / 1e9;
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Scene scene = Scene.Create(SceneScale.Normal);

    public void Dispose() => devices.Dispose();

    private RadioWorld Start() => new(scene, devices.AcceleratorFor(DeviceRole.Physics), _ => null);

    private Guid Add(string role, string shape, Pose pose, params (string Trait, string Key, PropertyValue Value)[] values)
    {
        var id = Guid.NewGuid();
        scene = SceneEditor.Apply(scene, new SceneEdit.Batch([new SceneEdit.AddObject(id, role + scene.Nodes.Count, null, [TraitKeys.Shape, TraitKeys.Electromagnetism]), new SceneEdit.SetPose(id, pose),
            new SceneEdit.SetProperty(id, TraitKeys.Shape, "kind", new PropertyValue.Text(shape)), new SceneEdit.SetProperty(id, TraitKeys.Electromagnetism, "role", new PropertyValue.Text(role)),
            .. values.Select(v => new SceneEdit.SetProperty(id, v.Trait, v.Key, v.Value))])).Scene;
        return id;
    }

    private Guid Antenna(Vector3D position, double phase = 0, QuaternionD? turn = null) => Add("antenna", "cylinder", new(position, turn ?? QuaternionD.Identity),
        (TraitKeys.Shape, "radius", new PropertyValue.Real(0.002)), (TraitKeys.Shape, "height", new PropertyValue.Real(wave / 2)), (TraitKeys.Electromagnetism, "phase", new PropertyValue.Real(phase)));

    /// <summary>計算する範囲を、電場を測る点まで広げる。範囲の外側では、電波が吸収されて弱くなる。</summary>
    private void Widen(QuaternionD turn)
    {
        var id = Guid.NewGuid();
        scene = SceneEditor.Apply(scene, new SceneEdit.Batch([new SceneEdit.AddObject(id, "section", null, [TraitKeys.FieldSlice]), new SceneEdit.SetPose(id, new(Vector3D.Zero, turn)),
            new SceneEdit.SetProperty(id, TraitKeys.FieldSlice, "width", new PropertyValue.Real(1.1 * wave)), new SceneEdit.SetProperty(id, TraitKeys.FieldSlice, "height", new PropertyValue.Real(0.1 * wave))])).Scene;
    }

    /// <summary>十分に時間が経った後の、点ごとの電場の、向き along の成分の振幅。</summary>
    private static double[] Amplitude(RadioWorld world, Vector3D[] at, Vector3D along)
    {
        var period = (int)Math.Round(1e-9 / world.TimeStep);
        for (var i = 0; i < 6 * period; i++)
            world.Step();
        var (cos, sin) = (new double[at.Length], new double[at.Length]);
        for (var i = 0; i < period; i++)
        {
            world.Step();
            var e = world.Field(at, true);
            for (var k = 0; k < at.Length; k++)
            {
                cos[k] += Vector3D.Dot(e[k], along) * Math.Cos(2 * Math.PI * i / period) * 2 / period;
                sin[k] += Vector3D.Dot(e[k], along) * Math.Sin(2 * Math.PI * i / period) * 2 / period;
            }
        }
        return [.. cos.Zip(sin, (c, s) => Math.Sqrt(c * c + s * s))];
    }

    /// <summary>電流の振幅が 1 A の時に送り出す電力と、真横の電場が、細い半波長アンテナの厳密解に合う。傾けて置いても変わらない。</summary>
    [Theory]
    [InlineData(0)]
    [InlineData(0.6)]
    public void Half_wave_antenna_radiates_the_exact_power(double tilt)
    {
        var turn = new QuaternionD(0, Math.Sin(tilt / 2), 0, Math.Cos(tilt / 2));
        var id = Antenna(Vector3D.Zero, turn: turn);
        Widen(turn);
        using var world = Start();
        var side = Amplitude(world, [turn.Rotate(new(wave / 2, 0, 0))], turn.Rotate(Vector3D.UnitZ))[0];
        // R = η/(2π) ∫ cos²((π/2)cosθ)/sinθ dθ
        const int n = 2000;
        var resistance = Enumerable.Range(0, n).Select(i => Math.PI * (i + 0.5) / n).Sum(a => Math.Pow(Math.Cos(Math.PI / 2 * Math.Cos(a)), 2) / Math.Sin(a)) * Math.PI / n * 376.730313 / (2 * Math.PI);
        var power = world.Look().Bodies[id].Radiated!.Value / (resistance / 2);
        var field = side / (376.730313 / (2 * Math.PI) / Math.Sqrt(0.25 + 1.0 / 16) / wave);
        Assert.True(power is > 0.97 and < 1.03 && field is > 0.97 and < 1.03, $"電力 {power}、電場 {field}");
    }

    /// <summary>1/4 波長だけ離した2本を 1/4 周期ずらすと、電波は遅れた方の向きへ強く出る。</summary>
    [Fact]
    public void Two_antennas_steer_the_beam()
    {
        Antenna(new(-wave / 8, 0, 0));
        Antenna(new(wave / 8, 0, 0), Math.PI / 2);
        Widen(QuaternionD.Identity);
        using var world = Start();
        var found = Amplitude(world, [new(wave / 2, 0, 0), new(-wave / 2, 0, 0)], Vector3D.UnitZ);
        double Exact(double x)
        {
            var (re, im) = (0.0, 0.0);
            foreach (var (at, late) in new[] { (-wave / 8, 0.0), (wave / 8, Math.PI / 2) })
            {
                var r = Math.Sqrt((x - at) * (x - at) + wave * wave / 16);
                var (size, angle) = (376.730313 / (2 * Math.PI) / r, 2 * Math.PI * r / wave + late);
                (re, im) = (re + size * Math.Cos(angle), im + size * Math.Sin(angle));
            }
            return Math.Sqrt(re * re + im * im);
        }
        var (front, back) = (Exact(wave / 2), Exact(-wave / 2));
        Assert.True(Math.Abs(found[0] - front) < 0.03 * front && Math.Abs(found[1] - back) < 0.03 * front, $"前 {found[0]} / {front}、後ろ {found[1]} / {back}");
    }

    /// <summary>遮る物の有無で解き方を変えても、電場、磁場、電力が 1% 以内で合う。斜めに置いた2本の、近くと遠くで比べる。</summary>
    [Fact]
    public void Exact_and_grid_solutions_agree()
    {
        Antenna(new(-0.03, 0.01, 0), turn: new(0, Math.Sin(0.3), 0, Math.Cos(0.3)));
        Antenna(new(0.07, 0, 0.02), 1);
        Widen(QuaternionD.Identity);
        Assert.True(AntennaWorld.Fits(scene));
        using var exact = new AntennaWorld(scene);
        using var grid = Start();
        Vector3D[] at = [new(-0.12, 0.01, 0.03), new(0.02, 0.05, 0), new(0.15, -0.02, 0.05), new(0, -0.03, 0.12)];
        var period = (int)Math.Round(1e-9 / grid.TimeStep);
        for (var i = 0; i < 6 * period; i++)
            grid.Step();
        foreach (var electric in new[] { true, false })
        {
            // 1周期の間の、強さの2乗の平均で比べる。
            double[] Mean(IWorld world, Func<Vector3D[], bool, Vector3D[]> field)
            {
                var steps = (int)Math.Round(1e-9 / world.TimeStep);
                var sum = new double[at.Length];
                for (var i = 0; i < steps; i++)
                {
                    world.Step();
                    foreach (var (k, v) in field(at, electric).Index())
                        sum[k] += Vector3D.Dot(v, v) / steps;
                }
                return Array.ConvertAll(sum, Math.Sqrt);
            }

            foreach (var (a, b) in Mean(grid, grid.Field).Zip(Mean(exact, exact.Field)))
                Assert.InRange(a / b, 0.99, 1.01);
        }
        Assert.InRange(grid.Look().Bodies.Values.First().Radiated!.Value / exact.Look().Bodies.Values.First().Radiated!.Value, 0.99, 1.01);
    }

    /// <summary>波長がアンテナよりずっと長いと、磁場はビオ–サバールの法則に、電場は両端の電荷のクーロンの法則に近づく。</summary>
    [Fact]
    public void Slow_antenna_approaches_the_quasi_static_laws()
    {
        const double half = 0.1, length = 300;
        var wire = WireAntenna.Of(new(0, 0, -half), new(0, 0, half), 1, 0, length);
        var at = new Vector3D(0.08, 0, 0.05);
        var (magnetic, electric) = (Vector3D.Zero, Vector3D.Zero);
        const int n = 20000;
        for (var i = 0; i < n; i++)
        {
            var s = ((i + 0.5) / n * 2 - 1) * half;
            var from = at - new Vector3D(0, 0, s);
            magnetic += Vector3D.Cross(Vector3D.UnitZ, from) * (Electromagnetism.Permeability / (4 * Math.PI) * wire.Current(s) * (2 * half / n) / Math.Pow(from.Length, 3));
            // 電流が場所で減る分だけ、電荷がたまる。電流は1 A からまっすぐ 0 へ減る。
            electric += Electromagnetism.Coulomb(Math.Sign(s) / half / (2 * Math.PI * Electromagnetism.LightSpeed / length) * (2 * half / n), from);
        }
        // 電流は sin、たまる電荷は −cos で変わる。
        Assert.InRange((wire.Field(at, false).Real - magnetic).Length / magnetic.Length, 0, 0.01);
        Assert.InRange((wire.Field(at, true).Imaginary + electric).Length / electric.Length, 0, 0.01);
    }

    /// <summary>金属の板の裏には、電波がほとんど届かない。場の断面にもそのとおりに出る。</summary>
    [Fact]
    public void Metal_plate_casts_a_shadow_on_the_section()
    {
        Antenna(new(-wave / 2, 0, 0));
        Add("matter", "box", Pose.Identity, (TraitKeys.Shape, "size", new PropertyValue.Vector(new(0.05, 2 * wave, 2 * wave))));
        var section = Guid.NewGuid();
        scene = SceneEditor.Apply(scene, new SceneEdit.Batch([new SceneEdit.AddObject(section, "section", null, [TraitKeys.FieldSlice]), new SceneEdit.SetProperty(section, TraitKeys.FieldSlice, "quantity", new PropertyValue.Text("electric")),
            new SceneEdit.SetProperty(section, TraitKeys.FieldSlice, "width", new PropertyValue.Real(1.5 * wave)), new SceneEdit.SetProperty(section, TraitKeys.FieldSlice, "height", new PropertyValue.Real(wave / 2))])).Scene;
        using var world = Start();
        for (var i = 0; i < 4e-9 / world.TimeStep; i++)
            world.Step();
        var slice = world.Look().Surfaces[section].Slice!;
        double Mean(double from, double to) => slice.Values.Where((_, i) => ((double)(i % slice.X) / (slice.X - 1) - 0.5) * 1.5 is var x && x > from && x < to).Average(v => (double)v);
        Assert.InRange(Mean(0.15, 0.7) / Mean(-0.7, -0.15), 0, 0.15);
        Assert.False(slice.Signed);
    }

    [Fact]
    public void Magnets_and_different_frequencies_are_refused()
    {
        Antenna(Vector3D.Zero);
        var before = scene;
        Add("magnet", "cylinder", new(new(1, 0, 0), QuaternionD.Identity));
        Assert.Contains("一緒に計算できません", Assert.Throws<WorldException>(() => new AntennaWorld(scene)).Error.Message.Ja);
        scene = before;
        Add("antenna", "cylinder", Pose.Identity, (TraitKeys.Electromagnetism, "frequency", new PropertyValue.Real(2e9)));
        Assert.Contains("周波数", Assert.Throws<WorldException>(Start).Error.Message.Ja);
        scene = before;
        Add("matter", "box", new(new(30, 0, 0), QuaternionD.Identity));
        Assert.Contains("広すぎて", Assert.Throws<WorldException>(Start).Error.Message.Ja);
    }
}
