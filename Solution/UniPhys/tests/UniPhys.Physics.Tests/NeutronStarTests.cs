using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Fields;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>時空と一緒に動く気体と、中性子星。合格とする差は docs/plan/M9.md の Q-7。</summary>
public sealed class NeutronStarTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private ILGPU.Runtime.Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    /// <summary>公表値は Font ほか 2002。</summary>
    [Fact]
    public void Balanced_star_and_its_small_pulses_match_the_published_values()
    {
        var star = new RelativisticStar(1.28e-3);
        Assert.InRange(star.Mass, 1.3995, 1.4005);
        Assert.InRange(star.Radius * RelativisticStar.Meter, 14.14e3, 14.17e3);
        double Pitch(int nodes) => Math.Sqrt(star.Pulse(nodes)) / (2 * Math.PI * RelativisticStar.Second);
        Assert.InRange(Pitch(0) / 1450, 0.99, 1.01);
        Assert.InRange(Pitch(1) / 3958, 0.99, 1.01);
        Assert.InRange(Pitch(2) / 5935, 0.99, 1.01);
        // 表面の外と中で、時空がつながる。
        var (inside, outside) = (star.At(star.Even * (1 - 1e-9)), star.At(star.Even * (1 + 1e-9)));
        Assert.Equal(outside.Lapse, inside.Lapse, 6);
        Assert.Equal(outside.Stretch, inside.Stretch, 6);
    }

    /// <summary>支えられる最も重い星を過ぎると、小さな揺れが育つ解に変わる。</summary>
    [Fact]
    public void Star_loses_its_balance_at_the_greatest_mass()
    {
        double Mass(double density) => new RelativisticStar(density).Mass;
        var most = Enumerable.Range(0, 21).Select(i => 2.7e-3 + i * 5e-5).MaxBy(Mass);
        Assert.InRange(Mass(most), 1.635, 1.64);
        Assert.True(new RelativisticStar(most - 1.5e-4).Pulse() > 0);
        Assert.True(new RelativisticStar(most + 1.5e-4).Pulse() < 0);
    }

    /// <summary>GPU と同じカーネルと、CPU でまとめて計算する道すじは、同じ答えになる。</summary>
    [Fact]
    public void Wide_path_agrees_with_the_kernel()
    {
        var star = new RelativisticStar(1.28e-3);
        var grid = new SpacetimeGrid(32, 1, 25, 8.5, true, false, true);
        var law = new GasLaw(2, 1e-9, 1e-7);
        Func<Vector3D, SpacetimePoint> start = p => StarStart.Of(star, 0.05)(p - new Vector3D(0, 1.3, 0));
        using var wide = new SpacetimeSolver(Accelerator, grid, start, slowing: 1, damping: 0.1, gas: law);
        using var plain = new SpacetimeSolver(Accelerator, grid, start, slowing: 1, damping: 0.1, wide: false, gas: law);
        for (var i = 0; i < 4; i++)
        {
            wide.Step(0.3);
            plain.Step(0.3);
        }
        var (a, b) = (wide.Read(), plain.Read());
        for (var k = 0; k < 16; k += 2)
            for (var j = 0; j < 32; j++)
                for (var i = 0; i < 16; i += 3)
                {
                    var (p, q) = (a(i, j, k), b(i, j, k));
                    Assert.Equal(q.Bend, p.Bend, 5);
                    Assert.Equal(q.Gas!.Value.Density / star.Density, p.Gas!.Value.Density / star.Density, 4);
                    Assert.Equal(q.Gas.Value.Flow.Y, p.Gas.Value.Flow.Y, 3);
                }
    }

    [Fact]
    public void Star_keeps_its_balance_and_its_matter()
    {
        var star = new RelativisticStar(1.28e-3);
        using var solver = StarStart.Solve(Accelerator, star, 48, 0);
        double Matter()
        {
            var (read, grid, n) = (solver.Read(), solver.Grid, solver.Grid.Count(true));
            double[] width = [.. Enumerable.Range(0, n).Select(i => grid.Map(i + 0.5, 0).First)];
            var sum = 0.0;
            for (var k = 0; k < n; k++)
                for (var j = 0; j < n; j++)
                    for (var i = 0; i < n; i++)
                    {
                        var p = read(i, j, k);
                        var gas = p.Gas!.Value;
                        sum += 8 * width[i] * width[j] * width[k] * gas.Density * Math.Sqrt(1 + gas.Flow.Length * gas.Flow.Length / p.Shrink) * Math.Pow(p.Shrink, -1.5);
                    }
            return sum;
        }
        var before = Matter();
        // 星の中の粒子の質量は 1.506（Font ほか 2002）。
        Assert.InRange(before, 1.500, 1.512);
        solver.Advance(60);
        Assert.InRange(Matter() / before, 0.9995, 1.0005);
        var middle = solver.Read()(0, 0, 0);
        Assert.InRange(middle.Gas!.Value.Density / star.Density, 0.97, 1.01);
        Assert.InRange(middle.Lapse / star.At(0).Lapse, 0.99, 1.01);
    }

    /// <summary>重すぎる星は、始めと同じ質量のブラックホールになる。</summary>
    [Fact]
    public void Too_heavy_star_becomes_a_black_hole()
    {
        var id = new Guid(1, 0, 0, new byte[8]);
        SceneEdit Set(string key, PropertyValue value) => new SceneEdit.SetProperty(id, TraitKeys.NeutronStar, key, value);
        var scene = SceneEditor.Apply(Scene.Create(SceneScale.Macro), new SceneEdit.Batch([new SceneEdit.AddObject(id, "星", null, [TraitKeys.NeutronStar]),
            Set("density", new PropertyValue.Real(4.94e18)), Set("push", new PropertyValue.Real(-0.05)), Set("grid", new PropertyValue.Text("coarse"))])).Scene;
        using var world = new NeutronStarWorld(scene, Accelerator);
        NeutronStarReport Report() => world.Look().Bodies[id].NeutronStar!;
        Assert.InRange(Report().Radius, 8.4e3, 8.7e3);
        for (var i = 0; i < 40 && Report().Hole is null; i++)
            for (var k = 0; k < 10; k++)
                world.Step();
        for (var i = 0; i < 60; i++)
            world.Step();
        Assert.InRange(Report().Hole!.Value / (new RelativisticStar(8e-3).Mass * StarField.Sun), 0.98, 1.02);
        Assert.Null(world.Halt);
    }
}
