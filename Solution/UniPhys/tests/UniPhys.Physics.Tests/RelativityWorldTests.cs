using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>光速に近い速さで動く物体のシーン（M6 の L-4、L-5、L-7）。</summary>
public sealed class RelativityWorldTests
{
    private const double light = 299_792_458;
    private Scene scene = Scene.Create(SceneScale.Normal);

    private Guid Add(string name, Vector3D position, Vector3D velocity, string kind = "box", Vector3D? spin = null, string model = "auto")
    {
        var id = Guid.NewGuid();
        scene = SceneEditor.Apply(scene, new SceneEdit.Batch([new SceneEdit.AddObject(id, name, null, [TraitKeys.Shape, TraitKeys.Dynamics]), new SceneEdit.SetPose(id, new(position, QuaternionD.Identity)),
            new SceneEdit.SetProperty(id, TraitKeys.Shape, "kind", new PropertyValue.Text(kind)), new SceneEdit.SetProperty(id, TraitKeys.Dynamics, "density", new PropertyValue.Real(1000)), new SceneEdit.SetProperty(id, TraitKeys.Dynamics, "model", new PropertyValue.Text(model)),
            new SceneEdit.SetProperty(id, TraitKeys.Dynamics, "velocity", new PropertyValue.Vector(velocity)), new SceneEdit.SetProperty(id, TraitKeys.Dynamics, "angularVelocity", new PropertyValue.Vector(spin ?? Vector3D.Zero))])).Scene;
        return id;
    }

    /// <summary>L-4: 光速の 0.994 倍のミュー粒子が大気を 15 km 進む間に、一緒に動く時計は約 5.5 µs しか進まない。</summary>
    [Fact]
    public void Muon_clock_runs_slow()
    {
        var id = Add("ミュー粒子", Vector3D.Zero, new(0, 0, -0.994 * light));
        Assert.True(RelativityWorld.Fits(scene));
        using var world = new RelativityWorld(scene, _ => null);
        while (world.Look().Poses[id].Position.Z > -15000)
            world.Step();
        var body = world.Look().Bodies[id];
        var time = -world.Look().Poses[id].Position.Z / (0.994 * light);
        Assert.Equal(1, body.Clock!.Value.Time / (time * Math.Sqrt(1 - 0.994 * 0.994)), 1e-9);
        Assert.InRange(body.Clock!.Value.Time, 5.4e-6, 5.6e-6);
        // 1 m³ の水の運動エネルギー (γ − 1)mc²。
        Assert.Equal(1, body.KineticEnergy / ((1 / Math.Sqrt(1 - 0.994 * 0.994) - 1) * 1000 * light * light), 1e-9);
    }

    /// <summary>遅い物体では、運動エネルギーがニュートン力学の値になる。回転も時計の遅れに従う。</summary>
    [Fact]
    public void Slow_companion_follows_newton()
    {
        var fast = Add("速い", new(0, 10, 0), new(0.6 * light, 0, 0), spin: new(0, 0, 1e5));
        var slow = Add("遅い", Vector3D.Zero, new(30, 0, 0));
        using var world = new RelativityWorld(scene, _ => null);
        for (var i = 0; i < 100; i++)
            world.Step();
        var view = world.Look();
        Assert.Equal(1, view.Bodies[slow].KineticEnergy / (0.5 * 1000 * 900), 1e-9);
        Assert.Equal(0.8, view.Bodies[fast].Clock!.Value.Time / view.Bodies[slow].Clock!.Value.Time, 1e-9);
        Assert.Equal(1e5 * view.Bodies[fast].Clock!.Value.Time, 2 * Math.Asin(view.Poses[fast].Rotation.Z), 1e-9);
    }

    /// <summary>長さ 1 m の箱は、光速の 0.8 倍で 0.6 m に縮むので、縮まない時より遅くぶつかる。</summary>
    [Fact]
    public void Contracted_body_hits_later()
    {
        var id = Add("箱", Vector3D.Zero, new(0.8 * light, 0, 0));
        Add("壁", new(5, 0, 0), Vector3D.Zero, model: "fixed");
        using var world = new RelativityWorld(scene, _ => null);
        while (world.Halt is null)
            world.Step();
        // 壁の面は 4.5 m。箱の先は、中心から 0.3 m。
        Assert.InRange(world.Look().Poses[id].Position.X, 4.2, 4.2 + 1.01 * 0.8 * light * world.TimeStep);
        Assert.Contains("ぶつかりました", world.Halt!.Value.Ja);
    }

    [Fact]
    public void Speed_of_light_and_fast_spin_are_refused()
    {
        Add("速すぎる", Vector3D.Zero, new(light, 0, 0));
        Assert.Contains("光速", Assert.Throws<WorldException>(() => new RelativityWorld(scene, _ => null)).Error.Message.Ja);
        scene = Scene.Create(SceneScale.Normal);
        Add("回りすぎ", Vector3D.Zero, new(0.5 * light, 0, 0), spin: new(0, 0, 1e8));
        Assert.Contains("回転", Assert.Throws<WorldException>(() => new RelativityWorld(scene, _ => null)).Error.Message.Ja);
    }

    [Fact]
    public void Magnets_are_refused_instead_of_ignored()
    {
        Add("箱", Vector3D.Zero, new(0.5 * light, 0, 0));
        scene = SceneEditor.Apply(scene, new SceneEdit.AddObject(Guid.NewGuid(), "磁石", null, [TraitKeys.Shape, TraitKeys.Dynamics, TraitKeys.Electromagnetism])).Scene;
        Assert.Contains("電磁気", Assert.Throws<WorldException>(() => new RelativityWorld(scene, _ => null)).Error.Message.Ja);
    }

    private void Set(Guid id, string key, PropertyValue value) => scene = SceneEditor.Apply(scene, new SceneEdit.SetProperty(id, TraitKeys.Dynamics, key, value)).Scene;

    private Guid Ball(string name, Vector3D position, Vector3D beta, double radius, double restitution = 1, double density = 1000)
    {
        var id = Add(name, position, beta * light, "sphere");
        scene = SceneEditor.Apply(scene, new SceneEdit.SetProperty(id, TraitKeys.Shape, "radius", new PropertyValue.Real(radius))).Scene;
        Set(id, "restitution", new PropertyValue.Real(restitution));
        Set(id, "density", new PropertyValue.Real(density));
        return id;
    }

    private static (double E, Vector3D P) Four(BodyReport b)
    {
        var beta = b.Velocity * (1 / light);
        var e = b.Mass / Math.Sqrt(1 - Vector3D.Dot(beta, beta));
        return (e, beta * e);
    }

    /// <summary>時刻 seconds まで進めた後の状態。</summary>
    private WorldView Run(double seconds)
    {
        using var world = new RelativityWorld(scene, _ => null);
        for (var i = 0; i < seconds / world.TimeStep; i++)
            world.Step();
        Assert.Null(world.Halt);
        return world.Look();
    }

    /// <summary>L-5: 斜めにぶつかった、重さの違う2つの球の運動量とエネルギーの和は変わらない。弾まない分は、熱（質量）になる。</summary>
    [Theory]
    [InlineData(1)]
    [InlineData(0.5)]
    [InlineData(0)]
    public void Collision_keeps_momentum_and_energy(double restitution)
    {
        var a = Ball("右へ", new(-3, 0.5, 0), new(0.8, 0, 0), 1, restitution);
        var b = Ball("左へ", new(3, 0, 0.3), new(-0.6, 0.1, 0), 0.7, restitution, 4000);
        var (before, after) = (Run(0), Run(5e-8));
        var (p, q, r, s) = (Four(before.Bodies[a]), Four(before.Bodies[b]), Four(after.Bodies[a]), Four(after.Bodies[b]));
        var total = p.E + q.E;
        Assert.True((r.P - p.P).Length > 0.1 * total);
        Assert.InRange((r.E + s.E) / total - 1, -1e-9, 1e-9);
        Assert.InRange((r.P + s.P - p.P - q.P).Length / total, 0, 1e-9);
        // 2つの速さの差（相手から見た γ）は、弾む衝突では変わらない。
        double Relative((double E, Vector3D P) x, (double E, Vector3D P) y, double m) => (x.E * y.E - Vector3D.Dot(x.P, y.P)) / m;
        var (first, last) = (Relative(p, q, before.Bodies[a].Mass * before.Bodies[b].Mass), Relative(r, s, after.Bodies[a].Mass * after.Bodies[b].Mass));
        if (restitution == 1)
        {
            Assert.InRange(last / first - 1, -1e-9, 1e-9);
            Assert.InRange(after.Bodies[a].Mass / before.Bodies[a].Mass - 1, -1e-12, 1e-12);
        }
        else
            Assert.True(last < first && after.Total.Heat > 0);
        Assert.InRange(after.Total.EnergyError, 0, 1e-9);
        Assert.InRange(after.Total.MomentumError, 0, 1e-9);
    }

    /// <summary>L-5: 同じ球どうしの正面衝突では、速さが入れ替わる。横に動く人が見ても、速度の合成のとおりになる。</summary>
    [Theory]
    [InlineData(0)]
    [InlineData(0.7)]
    public void Equal_balls_swap_velocities(double frame)
    {
        // 速度 v を、−Y へ frame で動く人から見たもの。
        Vector3D Seen(double v) => new(v * Math.Sqrt(1 - frame * frame), frame, 0);
        var a = Ball("動く", new(-2, 0, 0), Seen(0.6), 0.5);
        var b = Ball("止まる", new(1, 0, 0), Seen(0), 0.5);
        var after = Run(4e-8);
        // 横に動く人には、触れた瞬間の 2 つの中心が、同じ時刻には並ばない。そのずれを始めの位置に入れていないので、正面衝突は frame = 0 だけ。
        if (frame == 0)
        {
            Assert.InRange((after.Bodies[a].Velocity * (1 / light)).Length, 0, 1e-9);
            Assert.InRange((after.Bodies[b].Velocity * (1 / light) - Seen(0.6)).Length, 0, 1e-9);
        }
        var sum = Four(after.Bodies[a]).P + Four(after.Bodies[b]).P;
        var start = Run(0);
        Assert.InRange((sum - Four(start.Bodies[a]).P - Four(start.Bodies[b]).P).Length / sum.Length, 0, 1e-9);
    }

    /// <summary>弾む球は、壁で同じ速さのまま跳ね返る。弾まない分は熱になり、エネルギーの和は変わらない。</summary>
    [Fact]
    public void Ball_bounces_off_a_wall()
    {
        var a = Ball("球", Vector3D.Zero, new(0.8, 0.3, 0), 0.5, 0.6);
        var wall = Add("壁", new(5, 0, 0), Vector3D.Zero, model: "fixed");
        scene = SceneEditor.Apply(scene, new SceneEdit.SetProperty(wall, TraitKeys.Shape, "size", new PropertyValue.Vector(new(1, 20, 20)))).Scene;
        Set(wall, "restitution", new PropertyValue.Real(0.6));
        var (before, after) = (Run(0).Bodies[a], Run(3e-8));
        var (p, q) = (Four(before), Four(after.Bodies[a]));
        Assert.Equal(-0.6, q.P.X / p.P.X, 1e-9);
        Assert.Equal(1, q.P.Y / p.P.Y, 1e-9);
        Assert.Equal(1, q.E / p.E, 1e-9);
        Assert.InRange(after.Total.EnergyError, 0, 1e-9);
        Assert.InRange(after.Total.MomentumError, 0, 1e-9);
        // 触れた時の中心は、壁の面 4.5 m から、縮んだ半径だけ手前。
        var (b, r) = (new Vector3D(0.8, 0.3, 0), 0.5);
        var hit = 4.5 - r * Math.Sqrt(1 - b.X * b.X);
        var back = after.Bodies[a].Velocity.X / light;
        Assert.Equal(hit + back * light * (after.Bodies[a].Clock is { } ? Now(3e-8) - hit / (0.8 * light) : 0), after.Poses[a].Position.X, 1e-6);
    }

    private double Now(double seconds)
    {
        using var world = new RelativityWorld(scene, _ => null);
        return Math.Ceiling(seconds / world.TimeStep) * world.TimeStep;
    }

    /// <summary>L-7: 同じ推力で同時に出発した2台の間は、止まっている人から見て変わらず、乗っている人から見れば γ 倍に開く。</summary>
    [Fact]
    public void Bell_spaceships_drift_apart_for_the_crew()
    {
        var (a, b) = (Add("後ろ", Vector3D.Zero, Vector3D.Zero), Add("前", new(10, 0, 0), Vector3D.Zero));
        var push = light * light / 50;
        foreach (var id in new[] { a, b })
            Set(id, "thrust", new PropertyValue.Vector(new(push, 0, 0)));
        Assert.True(RelativityWorld.Fits(scene));
        var after = Run(2.5e-7);
        var t = Now(2.5e-7);
        var k = push * t / light;
        var (x, y) = (after.Poses[a].Position.X, after.Poses[b].Position.X);
        Assert.Equal(1, x / (light * light / push * (Math.Sqrt(1 + k * k) - 1)), 1e-9);
        Assert.Equal(1, after.Bodies[a].Clock!.Value.Time / (light / push * Math.Asinh(k)), 1e-9);
        // 乗っている人から見た間は、止まっている人から見た間の γ 倍。
        Assert.Equal(1, (y - x) * after.Bodies[a].Clock!.Value.Gamma / (10 * Math.Sqrt(1 + k * k)), 1e-3);
        Assert.InRange(after.Total.EnergyError, 0, 1e-9);
        Assert.InRange(after.Total.MomentumError, 0, 1e-9);
        // 過去の動きは、途切れずに時刻0の前まで続く。
        var past = after.Bodies[a].Past;
        Assert.Equal(0, past[0].Since);
        Assert.Equal(double.PositiveInfinity, past[^1].Until);
        for (var i = 1; i < past.Length; i++)
        {
            Assert.Equal(past[i - 1].Until, past[i].Since, 1e-18);
            var (p, q) = (past[i - 1], past[i]);
            Assert.InRange((p.Pose.Position - p.Velocity * p.Until - q.Pose.Position + q.Velocity * q.Since).Length, 0, 1e-6);
        }
    }
}
