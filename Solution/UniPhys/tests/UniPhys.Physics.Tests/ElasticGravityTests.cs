using System.Collections.Immutable;
using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>弾性体が関わる万有引力（docs/specification/08_rigid_gravity.md）。</summary>
public sealed class ElasticGravityTests : IDisposable
{
    private static readonly WorldDetail Coarse = new(4, 60_000);
    private readonly ComputeDevices devices = new(cpuOnly: true);
    private Scene scene = Scene.Create(SceneScale.Normal);

    public void Dispose() => devices.Dispose();

    private ILGPU.Runtime.Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);
    private SceneWorld World(bool mpm = false) => new(scene, Accelerator, _ => null, Coarse, mpm ? (a, bodies, spins, h, outlines, g, solids) => new MpmField(a, bodies, spins, h, outlines, g, solids) : null);

    private Guid Add(string kind, Vector3D position, string model, double size, double density, double young, Vector3D velocity = default, double height = 0)
    {
        var id = Guid.NewGuid();
        SceneEdit Set(string trait, string key, PropertyValue value) => new SceneEdit.SetProperty(id, trait, key, value);
        scene = SceneEditor.Apply(scene, new SceneEdit.Batch([
            new SceneEdit.AddObject(id, kind + scene.Nodes.Count, null, [TraitKeys.Shape, TraitKeys.Dynamics]), new SceneEdit.SetPose(id, new(position, QuaternionD.FromEuler(new(0, height > 0 ? Math.PI / 4 : 0, 0)))),
            Set(TraitKeys.Shape, "kind", new PropertyValue.Text(kind)), Set(TraitKeys.Shape, "radius", new PropertyValue.Real(size)), Set(TraitKeys.Shape, "height", new PropertyValue.Real(height > 0 ? height : 2 * size)),
            Set(TraitKeys.Dynamics, "model", new PropertyValue.Text(model)), Set(TraitKeys.Dynamics, "density", new PropertyValue.Real(density)),
            Set(TraitKeys.Dynamics, "young", new PropertyValue.Real(young)), Set(TraitKeys.Dynamics, "velocity", new PropertyValue.Vector(velocity))])).Scene;
        return id;
    }

    private static double Kinetic(WorldView v, Guid id) => v.Bodies[id].KineticEnergy;

    /// <summary>何もない空間に止めて置いた、およそ 1 kg の物体2つ。引力で動き出し、運動エネルギーが式のとおりに増える。</summary>
    [Theory]
    [InlineData("elastic", "elastic", false)]
    [InlineData("elastic", "rigid", false)]
    [InlineData("elastic", "elastic", true)]
    [InlineData("elastic", "rigid", true)]
    public void Everyday_bodies_at_rest_start_to_fall_together(string first, string second, bool mpm)
    {
        var a = Add("sphere", Vector3D.Zero, first, 0.06, 1000, 1e6);
        var b = Add("sphere", new(1, 0, 0), second, 0.06, 1000, 1e6);
        using var world = World(mpm);
        var steps = (int)(10 / world.TimeStep);
        for (var i = 0; i < steps; i++)
            world.Step();
        var (view, time) = (world.Look(), steps * world.TimeStep);
        var (ma, mb) = (view.Bodies[a].Mass, view.Bodies[b].Mass);
        // 球を格子や粒子で表すと、重心がわずかにずれる。
        Assert.Equal(ma * Math.Pow(Newton.Constant * mb * time, 2) / 2, Kinetic(view, a), Kinetic(view, a) * 1e-3);
        Assert.Equal(mb * Math.Pow(Newton.Constant * ma * time, 2) / 2, Kinetic(view, b), Kinetic(view, b) * 1e-3);
        Assert.True(view.Bodies[a].Velocity.X > 0 && view.Bodies[b].Velocity.X < 0);
        Assert.InRange(view.Total.MomentumError, 0, 1e-9);
        Assert.Contains(view.Approximations, p => p.Target.En == "Attraction between bodies");
    }

    /// <summary>岩の小惑星が、離心率 0.5 の楕円軌道を回る。1周で元の所に戻る。</summary>
    [Theory]
    [InlineData("elastic", false)]
    [InlineData("rigid", false)]
    [InlineData("elastic", true)]
    public void Asteroids_follow_a_kepler_orbit(string second, bool mpm)
    {
        const double radius = 1e5, density = 3000, axis = 3e6, e = 0.5;
        var mass = density * 4 / 3 * Math.PI * radius * radius * radius;
        var speed = Math.Sqrt(Newton.Constant * 2 * mass / axis * (1 + e) / (1 - e));
        var a = Add("sphere", Vector3D.Zero, "elastic", radius, density, 5e10, new(0, -speed / 2, 0));
        var b = Add("sphere", new(axis * (1 - e), 0, 0), second, radius, density, 5e10, new(0, speed / 2, 0));
        using var world = World(mpm);
        var real = world.Look();
        // 格子や粒子で表した質量のわずかなずれを含めて、周期を決める。
        var mu = Newton.Constant * (real.Bodies[a].Mass + real.Bodies[b].Mass);
        var size = 1 / (2 / (axis * (1 - e)) - speed * speed / mu);
        var steps = (int)Math.Round(2 * Math.PI * Math.Sqrt(size * size * size / mu) / world.TimeStep);
        var farthest = 0.0;
        for (var i = 0; i < steps; i++)
        {
            world.Step();
            if (i == steps / 2)
                farthest = (world.Look().Poses[b].Position - world.Look().Poses[a].Position).Length;
        }
        var end = world.Look();
        Assert.Equal(2 * size - axis * (1 - e), farthest, axis * 1e-3);
        Assert.InRange((end.Poses[b].Position - end.Poses[a].Position - new Vector3D(axis * (1 - e), 0, 0)).Length / axis, 0, 2e-3);
        Assert.InRange(end.Total.EnergyError, -1e-5, 1e-5);
        Assert.InRange(end.Total.MomentumError, 0, 1e-6);
        Assert.InRange(end.Total.AngularMomentumError, 0, 1e-5);
    }

    /// <summary>止めて置いた小惑星が引き合って近づく。速さは、位置エネルギーの減った分で決まる。</summary>
    [Theory]
    [InlineData("elastic", false)]
    [InlineData("rigid", false)]
    [InlineData("elastic", true)]
    public void Falling_asteroids_gain_what_the_potential_loses(string second, bool mpm)
    {
        // 弾性体どうしは、格子に移った後まで調べる。
        const double radius = 1e5, density = 3000;
        var stop = second == "elastic" ? 2.9 : 3.3;
        var a = Add("sphere", Vector3D.Zero, "elastic", radius, density, 5e10);
        var b = Add("sphere", new(6 * radius, 0, 0), second, radius, density, 5e10);
        using var world = World(mpm);
        double Apart() => (world.Look().Poses[b].Position - world.Look().Poses[a].Position).Length;
        while (Apart() > stop * radius)
            world.Step();
        var v = world.Look();
        var expected = Math.Sqrt(2 * Newton.Constant * (v.Bodies[a].Mass + v.Bodies[b].Mass) * (1 / Apart() - 1 / (6 * radius)));
        Assert.Equal(1, (v.Bodies[a].Velocity.X - v.Bodies[b].Velocity.X) / expected, 1e-3);
        // 近づいて格子に移ると、格子の上の丸めと離散化の誤差が加わる。
        Assert.InRange(v.Total.EnergyError, -5e-3, 5e-3);
    }

    /// <summary>引き合いながらぶつかって離れる間も、引力の分を含めたエネルギーと運動量が保たれる。</summary>
    [Theory]
    [InlineData("elastic", false)]
    [InlineData("rigid", false)]
    [InlineData("elastic", true)]
    public void Attracting_asteroids_bounce_and_keep_their_energy(string second, bool mpm)
    {
        const double radius = 1e5, density = 3000, speed = 200;
        var a = Add("sphere", Vector3D.Zero, "elastic", radius, density, 5e10, new(speed / 2, 0, 0));
        var b = Add("sphere", new(2.05 * radius, 0, 0), second, radius, density, 5e10, new(-speed / 2, 0, 0));
        using var world = World(mpm);
        var squeezed = 0.0;
        WorldView v;
        do
        {
            world.Step();
            v = world.Look();
            squeezed = Math.Max(squeezed, v.Total.ElasticEnergy);
        }
        while (world.Halt is null && v.Bodies[a].Velocity.X > v.Bodies[b].Velocity.X - 0.5 * speed);
        Assert.Null(world.Halt);
        Assert.True(squeezed > 0.3 * v.Total.KineticEnergy);
        Assert.InRange(v.Total.MomentumError, 0, 1e-4);
        Assert.InRange(v.Total.EnergyError, mpm ? -0.35 : -1e-2, 1e-2);
    }

    /// <summary>斜めに置いた細長い弾性体は、重い相手の方へ向きを変える。剛体として解いた時と同じ速さで回る。</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Tide_turns_a_long_body_as_if_rigid(bool mpm)
    {
        const double density = 3000, apart = 6e5;
        (double Spin, WorldView View, double Time, double Cells) Run(string model, double? time)
        {
            scene = Scene.Create(SceneScale.Normal);
            var rod = Add("cylinder", Vector3D.Zero, model, 4e4, density, 5e10, height: 2.4e5);
            Add("sphere", new(apart, 0, 0), "rigid", 2e5, density, 5e10);
            using var world = World(mpm);
            // 弾性体は、格子に移ってから 100 秒の間も調べる。剛体は、同じ時刻まで進める。
            var (steps, solved) = (0, 0.0);
            while (time is { } end ? steps < Math.Round(end / world.TimeStep) : solved < 100 && steps < 5000)
            {
                world.Step();
                steps++;
                solved += world.Look().Total.Cells > 0 ? world.TimeStep : 0;
            }
            return (world.Look().Bodies[rod].AngularVelocity.Y, world.Look(), steps * world.TimeStep, world.Look().Total.Cells);
        }
        var soft = Run("elastic", null);
        var hard = Run("rigid", soft.Time);
        Assert.True(soft.Cells > 0, "回り始めたら格子で解く");
        Assert.True(Math.Abs(hard.Spin) > 1e-6, $"{hard.Spin}");
        Assert.InRange(soft.Spin / hard.Spin, 0.97, 1.03);
        Assert.InRange(soft.View.Total.MomentumError, 0, 1e-3);
        // 全エネルギーは、格子に移る時に重心が格子の幅の数%ずれる分だけ、1度だけ変わる。動き始めたばかりでは割合が大きいので、他のテストで調べる。
    }

    /// <summary>重さの割に柔らかすぎる物体は、省いた「自分の引力」が効くと知らせる。</summary>
    [Theory]
    [InlineData(1000, false)]
    [InlineData(2.4e9, true)]
    public void Own_gravity_is_reported_when_it_matters(double density, bool expected)
    {
        Add("sphere", Vector3D.Zero, "elastic", 1, density, 1e6);
        Add("sphere", new(10, 0, 0), "elastic", 1, density, 1e6);
        using var world = World();
        var own = world.Look().Approximations.Single(a => a.Target.En.EndsWith("their own gravity"));
        Assert.Equal(expected, own.Value > own.Bound);
    }

    /// <summary>同じ質量なら、柔らかさによらず、触れるまで剛体と同じ速さで近づく。触れた後の変形を計算できない時は、理由を伝えて止まる。</summary>
    [Theory]
    [InlineData(1e9, false)]
    [InlineData(1e12, false)]
    [InlineData(1e14, false)]
    [InlineData(1e9, true)]
    public void Heavy_soft_bodies_fall_together_like_rigid_ones(double density, bool mpm)
    {
        (double Time, WorldView View) Fall(string model, SceneWorld? world, Guid a, Guid b)
        {
            using (world)
            {
                var time = 0.0;
                while (world!.Halt is null && (world.Look().Poses[b].Position - world.Look().Poses[a].Position).Length > 1.3)
                {
                    world.Step();
                    time += world.TimeStep;
                }
                Assert.Null(world.Halt);
                var view = world.Look();
                while (model == "elastic" && world.Halt is null)
                {
                    world.Step();
                    Assert.True(world.Look().Poses[a].Position.IsFinite);
                    Assert.True((world.Look().Poses[b].Position - world.Look().Poses[a].Position).Length > 0.7);
                }
                if (model == "elastic")
                    Assert.Contains("重さの割に柔らかすぎる", world.Halt!.Value.Ja);
                return (time, view);
            }
        }
        (double, WorldView, Guid, Guid) Run(string model)
        {
            scene = Scene.Create(SceneScale.Normal);
            var (a, b) = (Add("sphere", Vector3D.Zero, model, 0.5, density, 1e6), Add("sphere", new(2, 0, 0), model, 0.5, density, 1e6));
            var (time, view) = Fall(model, World(mpm), a, b);
            return (time, view, a, b);
        }
        var (_, soft, a, b) = Run("elastic");
        var apart = (soft.Poses[b].Position - soft.Poses[a].Position).Length;
        // 止まった所から落ちた速さは、質量と距離だけで決まる。
        var expected = Math.Sqrt(2 * Newton.Constant * (soft.Bodies[a].Mass + soft.Bodies[b].Mass) * (1 / apart - 0.5));
        Assert.Equal(1, (soft.Bodies[a].Velocity.X - soft.Bodies[b].Velocity.X) / expected, 5e-3);
        var (_, hard, c, d) = Run("rigid");
        var gap = (hard.Poses[d].Position - hard.Poses[c].Position).Length;
        var speed = Math.Sqrt(2 * Newton.Constant * (hard.Bodies[c].Mass + hard.Bodies[d].Mass) * (1 / gap - 0.5));
        Assert.Equal(1, (hard.Bodies[c].Velocity.X - hard.Bodies[d].Velocity.X) / speed, 5e-3);
    }

    /// <summary>初めの設定のままの弾性体（約 500 kg、2 m 間隔）も、触れる直前まで格子を使わずに落ちる。残りのすき間で計算が急に重くなって、止まって見えることがない。</summary>
    [Fact]
    public void Default_bodies_stay_off_the_grid_until_they_touch()
    {
        var a = Add("sphere", Vector3D.Zero, "elastic", 0.5, 1000, 1e6);
        var b = Add("sphere", new(1.05, 0, 0), "elastic", 0.5, 1000, 1e6);
        using var world = World();
        var limit = 5_000_000;
        while (world.Look().Total.Cells == 0 && limit > 0)
            for (var i = 0; i < 500; i++, limit--)
                world.Step();
        var v = world.Look();
        Assert.True(limit > 0);
        Assert.InRange((v.Poses[b].Position - v.Poses[a].Position).Length, 0.999, 1.005);
        Assert.True(v.Bodies[a].Velocity.X > 0 && v.Bodies[b].Velocity.X < 0);
    }
}
