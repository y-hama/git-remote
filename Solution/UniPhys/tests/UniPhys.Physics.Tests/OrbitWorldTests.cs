using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Tests;

/// <summary>重力で回り合う天体のシーン。</summary>
public sealed class OrbitWorldTests
{
    private const double solar = 1.989e30, c = Electromagnetism.LightSpeed;

    /// <summary>近点から、a と e の楕円を回り始める2つの天体。</summary>
    private static Scene Pair(double first, double second, double a, double e, double radius, Vector3D spin = default)
    {
        var scene = Scene.Create(SceneScale.Normal);
        var (mass, r) = (first + second, a * (1 - e));
        var v = Math.Sqrt(PostNewtonianSolver.Gravity * mass / a * (1 + e) / (1 - e));
        foreach (var (m, share, turn) in new[] { (first, second / mass, Vector3D.Zero), (second, -first / mass, spin) })
        {
            var id = Guid.NewGuid();
            SceneEdit Set(string trait, string key, PropertyValue value) => new SceneEdit.SetProperty(id, trait, key, value);
            scene = SceneEditor.Apply(scene, new SceneEdit.Batch([new SceneEdit.AddObject(id, "天体", null, [TraitKeys.Shape, TraitKeys.Dynamics]), new SceneEdit.SetPose(id, new(new(r * share, 0, 0), QuaternionD.Identity)),
                Set(TraitKeys.Shape, "kind", new PropertyValue.Text("sphere")), Set(TraitKeys.Shape, "radius", new PropertyValue.Real(radius)), Set(TraitKeys.Dynamics, "density", new PropertyValue.Real(m / (4 * Math.PI / 3 * radius * radius * radius))),
                Set(TraitKeys.Dynamics, "velocity", new PropertyValue.Vector(new(0, v * share, 0))), Set(TraitKeys.Dynamics, "angularVelocity", new PropertyValue.Vector(turn)), Set(TraitKeys.Dynamics, "trail", new PropertyValue.Text("dots"))])).Scene;
        }
        return scene;
    }

    [Fact]
    public void Everyday_and_colliding_scenes_are_left_to_the_other_solver()
    {
        Assert.False(OrbitWorld.Fits(Pair(1, 1, 1, 0, 0.1)));
        Assert.False(OrbitWorld.Fits(Pair(solar, solar, 1e9, 0.9, 1e8)));
        Assert.False(OrbitWorld.Fits(Pair(solar, solar, 1e9, 0, 1e6) with { Gravity = new(0, 0, -9.8) }));
        Assert.True(OrbitWorld.Fits(Pair(solar, solar, 1e9, 0, 1e6)));
    }

    /// <summary>軌道の向きは理論どおりに回り、時計は遅れ、エネルギーの収支は合う。</summary>
    [Fact]
    public void Neutron_stars_turn_their_orbit_and_slow_their_clocks()
    {
        const double a = 1e9, e = 0.6;
        var scene = Pair(1.4 * solar, 1.4 * solar, a, e, 1.2e4);
        using var world = new OrbitWorld(scene);
        var gm = PostNewtonianSolver.Gravity * 2.8 * solar;
        var period = 2 * Math.PI * Math.Sqrt(a * a * a / gm);
        var steps = (int)(3.5 * period / world.TimeStep);
        for (var i = 0; i < steps; i++)
            world.Step();
        var look = world.Look();
        var orbit = look.Bodies.Values.First().Orbit!;
        Assert.Equal(3 * 6 * Math.PI * gm / (a * (1 - e * e) * c * c), orbit.Turned, 0.01 * orbit.Turned);
        Assert.InRange(orbit.Delay / (steps * world.TimeStep), 1e-6, 1e-4);
        Assert.InRange(Math.Abs(look.Total.EnergyError), 0, 1e-6);
        Assert.InRange(look.Total.MomentumError, 0, 1e-6);
        Assert.Null(world.Halt);
        // 物体そのものと、通った道の点。
        Assert.InRange(look.Surfaces.Values.First().Balls[1].Count, 300, 500);
    }

    /// <summary>近い連星は重力波を出して近づき、触れる前に、計算できる限界で止まる。</summary>
    [Fact]
    public void Close_neutron_stars_spiral_in_until_the_approximation_fails()
    {
        using var world = new OrbitWorld(Pair(1.4 * solar, 1.4 * solar, 7e4, 0, 1.2e4));
        var before = world.Look().Bodies.Values.First().Orbit!;
        for (var i = 0; i < 200_000 && world.Halt is null; i++)
            world.Step();
        var after = world.Look().Bodies.Values.First().Orbit!;
        Assert.NotNull(world.Halt);
        Assert.True(after.Distance < 0.7 * before.Distance && after.Waves > 3 * before.Waves);
    }

    [Fact]
    public void Too_strong_gravity_is_refused() => Assert.Throws<WorldException>(() => new OrbitWorld(Pair(1.4 * solar, 1.4 * solar, 3e4, 0, 1.2e4)));

    [Fact]
    public void Spinning_companion_tilts_the_axis()
    {
        // 自転の軸が軌道の面に寝ていると、測地歳差で向きが変わる。
        using var world = new OrbitWorld(Pair(1.4 * solar, 1.4 * solar, 1e8, 0, 1.2e4, new(10, 0, 0)));
        for (var i = 0; i < 2000; i++)
            world.Step();
        var time = 2000 * world.TimeStep;
        var gm = PostNewtonianSolver.Gravity * 1.4 * solar;
        // 質量の等しい2つでは、毎秒 (7/4) G m ω/(c² a) ずつ回る。
        var rate = 1.75 * gm / (c * c * 1e8) * Math.Sqrt(2 * gm / 1e24);
        Assert.Equal(rate * time, world.Look().Bodies.Values.Max(b => b.Orbit!.Tilt), 0.02 * rate * time);
    }
}
