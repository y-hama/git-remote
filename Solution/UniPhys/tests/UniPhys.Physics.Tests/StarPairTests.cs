using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Tests;

/// <summary>ぶつかる2つの中性子星。合格とする差は docs/plan/M9.md の Q-17、Q-18。</summary>
public sealed class StarPairTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private readonly RelativisticStar star = RelativisticStar.Of(1.4);

    public void Dispose() => devices.Dispose();

    [Theory]
    [InlineData(0.5)]
    [InlineData(1.4)]
    [InlineData(1.6)]
    public void Star_is_found_from_its_mass(double mass)
    {
        var found = RelativisticStar.Of(mass);
        Assert.InRange(found.Mass / mass, 0.999998, 1.000002);
        // 重い星ほど、小さい。
        Assert.True(found.Radius > RelativisticStar.Of(mass + 0.02).Radius);
        Assert.Throws<ArgumentOutOfRangeException>(() => RelativisticStar.Of(1.7));
    }

    /// <summary>Q-17。一定の速さで動く星のエネルギーは √(M² + P²)。</summary>
    [Fact]
    public void Moving_star_has_the_energy_of_its_motion()
    {
        var data = new StarPairData([new(star, Vector3D.Zero, new(0, 0.2, 0))]);
        Assert.InRange(data.Mass / Math.Sqrt(star.Mass * star.Mass + 0.04), 0.9999, 1.0001);
        // 星の中の粒子の質量は 1.506（Font ほか 2002）。
        Assert.InRange(data.Rest(), 1.500, 1.512);
    }

    /// <summary>Q-17。始めの時空の曲がりは、気体の運動量と釣り合う（運動量の拘束の式）。</summary>
    [Fact]
    public void Starting_curvature_matches_the_momentum_of_the_gas()
    {
        var pair = StarPair.Of(Node(("apart", new PropertyValue.Real(4e4))).Trait(TraitKeys.StarPair)!);
        var data = new StarPairData([new(pair.First, pair.FirstPlace, pair.Push), new(pair.Second, pair.SecondPlace, pair.Push * -1)], 48);
        Vector3D[] axes = [Vector3D.UnitX, Vector3D.UnitY, Vector3D.UnitZ];
        foreach (var place in new Vector3D[] { new(2, 1, 1.5), new(-3, 2, 0), new(0, -4, 1) })
        {
            var p = pair.FirstPlace + place;
            const double h = 0.05;
            // Â_yj = ψ⁶ Ã_yj の発散と、8π ψ⁶ S_y。
            double Strain(Vector3D at, int j)
            {
                var q = data.At(at);
                return Math.Pow(q.Shrink, -1.5) * (j == 0 ? q.Strain[1] : j == 1 ? q.Strain[3] : q.Strain[4]);
            }
            var spread = Enumerable.Range(0, 3).Sum(j => (Strain(p + axes[j] * h, j) - Strain(p - axes[j] * h, j)) / (2 * h));
            var here = data.At(p);
            var gas = here.Gas!.Value;
            var heavy = gas.Density + 2 * gas.Pressure;
            var flow = 8 * Math.PI * Math.Pow(here.Shrink, -2.5) * heavy * Math.Sqrt(1 + gas.Flow.Length * gas.Flow.Length / here.Shrink) * gas.Flow.Y;
            Assert.InRange(spread / flow, 0.998, 1.002);
        }
    }

    /// <summary>Q-18。回り始めの速さと、格子を細かくした前後の、物質の量と時計の進み。</summary>
    [Fact]
    public void Stars_orbit_and_survive_a_change_of_grid()
    {
        var pair = StarPair.Of(Node(("apart", new PropertyValue.Real(4e4))).Trait(TraitKeys.StarPair)!) with { Cells = 48 };
        var data = new StarPairData([new(pair.First, pair.FirstPlace, pair.Push), new(pair.Second, pair.SecondPlace, pair.Push * -1)], 32);
        using var solver = StarStart.Solve(devices.AcceleratorFor(DeviceRole.Physics), pair, data);
        var (before, _) = Matter(solver);
        solver.Advance(40);
        var (after, angle) = Matter(solver);
        Assert.InRange(after / before, 0.995, 1.005);
        // 角速度は、始めの間隔のケプラーの値に近い（始めの座標が落ち着く間は、時計と座標が動くので遅い）。
        Assert.InRange(angle / (40 * Math.Sqrt(pair.Mass / Math.Pow(pair.Apart, 3))), 0.5, 1);
        using var finer = StarStart.Finer(devices.AcceleratorFor(DeviceRole.Physics), pair, solver.Snapshot());
        Assert.True(finer.Grid.Finest < 0.5 * solver.Grid.Finest);
        Assert.InRange(finer.Snapshot().Lapse(Vector3D.Zero) - solver.Snapshot().Lapse(Vector3D.Zero), -1e-3, 1e-3);
        finer.Step(finer.LongestStep);
        Assert.True(double.IsFinite(finer.Read()(24, 24, 0).Lapse));
    }

    /// <summary>粒子の質量の合計と、質量の並びの向き。</summary>
    private static (double Whole, double Angle) Matter(SpacetimeSolver solver)
    {
        var (read, grid) = (solver.Read(), solver.Grid);
        double rest = 0, xx = 0, xy = 0, yy = 0;
        for (var k = 0; k < grid.Count(true); k++)
            for (var j = 0; j < grid.Cells; j++)
                for (var i = 0; i < grid.Cells; i++)
                {
                    var p = read(i, j, k);
                    var gas = p.Gas!.Value;
                    var (at, volume) = (solver.Center(i, j, k), 2 * grid.Map(grid.Offset(i, false), 0).First * grid.Map(grid.Offset(j, false), 1).First * grid.Map(grid.Offset(k, true), 2).First);
                    var mass = gas.Density * Math.Sqrt(1 + gas.Flow.Length * gas.Flow.Length / p.Shrink) * Math.Pow(p.Shrink, -1.5) * volume;
                    (rest, xx, xy, yy) = (rest + mass, xx + mass * at.X * at.X, xy + mass * at.X * at.Y, yy + mass * at.Y * at.Y);
                }
        return (rest, 0.5 * Math.Atan2(2 * xy, xx - yy));
    }

    private static SceneObject Node(params (string Key, PropertyValue Value)[] values) => (SceneObject)Build(values).Nodes[Id];

    private static readonly Guid Id = new(1, 0, 0, new byte[8]);

    private static Scene Build((string Key, PropertyValue Value)[] values) =>
        SceneEditor.Apply(Scene.Create(SceneScale.Macro), new SceneEdit.Batch([new SceneEdit.AddObject(Id, "星", null, [TraitKeys.StarPair]),
            .. values.Select(v => new SceneEdit.SetProperty(Id, TraitKeys.StarPair, v.Key, v.Value))])).Scene;

    /// <summary>シーンで動かすと、2つは引き合って近づく。</summary>
    [Fact]
    public void Stars_at_rest_fall_together()
    {
        using var world = new StarPairWorld(Build([("motion", new PropertyValue.Text("still")), ("apart", new PropertyValue.Real(2e4)), ("grid", new PropertyValue.Text("coarse"))]), devices.AcceleratorFor(DeviceRole.Physics));
        StarPairReport Report() => world.Look().Bodies[Id].StarPair!;
        // 触れない間隔に広げて始める。
        var start = Report();
        Assert.InRange(start.Distance, 2.5e4, 3e4);
        Assert.InRange(start.Rest / StarField.Sun, 2.95, 3.05);
        for (var i = 0; i < 60; i++)
            world.Step();
        var end = Report();
        Assert.InRange(end.Distance / start.Distance, 0.7, 0.97);
        Assert.InRange(end.Rest / start.Rest, 0.998, 1.002);
        Assert.Null(world.Halt);
    }
}
