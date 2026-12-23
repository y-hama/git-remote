using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>ブラックホールのまわりを回る物体（M8 の N-6〜N-9）。</summary>
public sealed class KerrWorldTests
{
    private const double light = 299_792_458;
    /// <summary>重力半径 GM/c² を 1500 km とする。</summary>
    private const double unit = 1.5e6;

    /// <summary>ブラックホールと、小さな球1つ。位置は GM/c²、速度は光速を1とする。</summary>
    private static (Scene Scene, Guid Body) Orbiting(double spin, Vector3D position, Vector3D velocity, double radius = 1000)
    {
        var (hole, body) = (Guid.NewGuid(), Guid.NewGuid());
        return (SceneEditor.Apply(Scene.Create(SceneScale.Macro), new SceneEdit.Batch([new SceneEdit.AddObject(hole, "ブラックホール", null, [TraitKeys.BlackHole]),
            new SceneEdit.SetProperty(hole, TraitKeys.BlackHole, "mass", new PropertyValue.Real(unit / Units.GravitationalRadius)), new SceneEdit.SetProperty(hole, TraitKeys.BlackHole, "spin", new PropertyValue.Real(spin)),
            new SceneEdit.AddObject(body, "球", null, [TraitKeys.Shape, TraitKeys.Dynamics]), new SceneEdit.SetPose(body, new(position * unit, QuaternionD.Identity)),
            new SceneEdit.SetProperty(body, TraitKeys.Shape, "radius", new PropertyValue.Real(radius)), new SceneEdit.SetProperty(body, TraitKeys.Dynamics, "velocity", new PropertyValue.Vector(velocity * light))])).Scene, body);
    }

    private static double Second => unit / light;

    /// <summary>N-6: 赤道面の円軌道。周期 2π(r^1.5 ± a) と、時計の遅れ。</summary>
    [Theory]
    [InlineData(0, 10, 1)]
    [InlineData(0.9, 6, 1)]
    [InlineData(0.9, 12, -1)]
    public void Circular_orbit(double spin, double r, int sign)
    {
        var rate = new KerrSpace(spin).Orbit(r, sign);
        // 遠くの人の座標では、赤道面の点は中心から √(r² + a²) だけ離れている。
        var far = Math.Sqrt(r * r + spin * spin);
        var (scene, id) = Orbiting(spin, new(far, 0, 0), new(0, far * rate, 0));
        using var world = new KerrWorld(scene, _ => null, () => throw new InvalidOperationException());
        var steps = 2000;
        for (var i = 0; i < steps; i++)
            world.Step();
        var time = steps * world.TimeStep / Second;
        var at = world.Look().Poses[id].Position * (1 / unit);
        var angle = rate * time;
        Assert.InRange((at - new Vector3D(Math.Cos(angle), Math.Sin(angle), 0) * far).Length / far, 0, 1e-9);
        var slow = (1 + sign * spin / Math.Pow(r, 1.5)) / Math.Sqrt(1 - 3 / r + 2 * sign * spin / Math.Pow(r, 1.5));
        var report = world.Look().Bodies[id];
        Assert.Equal(1, report.Clock!.Value.Gamma / slow, 1e-9);
        Assert.Equal(1, report.Clock.Value.Time / (time * Second / slow), 1e-9);
        Assert.Equal(1, report.Geodesic!.Value.Radius / (r * unit), 1e-9);
    }

    /// <summary>N-7: 傾いた、細長い軌道でも、エネルギー、角運動量、カーター定数が変わらない。</summary>
    [Theory]
    [InlineData(0.998)]
    [InlineData(-0.7)]
    public void Constants_of_motion(double spin)
    {
        var (scene, id) = Orbiting(spin, new(12, 0, 3), new(0.02, 0.26, 0.17));
        using var world = new KerrWorld(scene, _ => null, () => throw new InvalidOperationException());
        var space = new KerrSpace(spin);
        double Carter()
        {
            var view = world.Look();
            var (x, v) = (view.Poses[id].Position * (1 / unit), view.Bodies[id].Velocity * (1 / light));
            var (energy, turn, u) = (view.Bodies[id].Geodesic!.Value.Energy, view.Bodies[id].Geodesic!.Value.Turn / unit / light, space.Rate(x, v)!.Value);
            var r = space.Radius(x);
            var cos = x.Z / r;
            // z = r cosθ から、θ の変わる速さを求める。
            var fall = -(v.Z - Vector3D.Dot(space.Slope(x, r), v) * cos) / (r * Math.Sqrt(1 - cos * cos)) * u;
            var p = (r * r + spin * spin * cos * cos) * fall;
            return p * p + cos * cos * (spin * spin * (1 - energy * energy) + turn * turn / (1 - cos * cos));
        }
        var (first, start) = (Carter(), world.Look().Bodies[id].Geodesic!.Value);
        // 軌道を約20周。
        for (var i = 0; i < 40000; i++)
            world.Step();
        var last = world.Look();
        Assert.Equal(1, Carter() / first, 1e-7);
        Assert.InRange(last.Bodies[id].Geodesic!.Value.Radius / unit, 5, 100);
        Assert.InRange(last.Total.EnergyError, 0, 1e-9);
        Assert.Equal(1, last.Bodies[id].Geodesic!.Value.Turn / start.Turn, 1e-9);
    }

    /// <summary>N-8: 軌道の向きのずれ（近点移動）。厳密解の1周の角度 K(k) と比べる。</summary>
    [Fact]
    public void Perihelion_advance()
    {
        // 近点 10、遠点 20 の、回らないブラックホールのまわりの軌道。p = 40/3、e = 1/3。
        var (p, e) = (40.0 / 3, 1.0 / 3);
        var (energy, turn) = (Math.Sqrt(((p - 2) * (p - 2) - 4 * e * e) / (p * (p - 3 - e * e))), p / Math.Sqrt(p - 3 - e * e));
        var advance = 0.0;
        const int n = 2000;
        for (var i = 0; i < n; i++)
            advance += 2 * Math.PI / n / Math.Sqrt(1 - (6 + 2 * e * Math.Cos((i + 0.5) * Math.PI / n)) / p);
        // 遠点から始める。dφ/dt = L (1 − 2/r) / (E r²)。
        var (scene, id) = Orbiting(0, new(20, 0, 0), new(0, turn * 0.9 / (energy * 20), 0));
        using var world = new KerrWorld(scene, _ => null, () => throw new InvalidOperationException());
        Assert.Equal(1, world.Look().Bodies[id].Geodesic!.Value.Energy / energy, 1e-12);
        // 次の遠点は、中心へ向かう速さが 0 になる所。
        double Rising() => world.Look() is var v ? Vector3D.Dot(v.Poses[id].Position, v.Bodies[id].Velocity) / (unit * light) : 0;
        var (before, turned, last) = (0.0, 0.0, world.Look().Poses[id].Position);
        var inward = false;
        while (true)
        {
            world.Step();
            var (now, at) = (Rising(), world.Look().Poses[id].Position);
            var change = Math.Atan2(last.X * at.Y - last.Y * at.X, Vector3D.Dot(last, at));
            if (inward && before > 0 && now <= 0)
            {
                turned += change * before / (before - now);
                break;
            }
            inward |= now < -1e-3;
            (before, last) = (now, at);
            turned += change;
        }
        Assert.Equal(advance, turned, 1e-6);
    }

    /// <summary>N-9: 静かに落ちる物体。物体の時計では有限の時間で地平面に着き、遠くの人からは、張り付いて見える。</summary>
    [Fact]
    public void Falls_and_freezes()
    {
        var (scene, id) = Orbiting(0, new(10, 0, 0), Vector3D.Zero);
        using var world = new KerrWorld(scene, _ => null, () => throw new InvalidOperationException());
        for (var i = 0; i < 2000; i++)
            world.Step();
        var view = world.Look();
        Assert.Null(world.Halt);
        Assert.InRange(view.Bodies[id].Geodesic!.Value.Radius / unit, 2, 2 + 2e-6);
        // サイクロイドの式。r = 10 から 2 まで。
        var cycle = Math.Acos(2 * 2 / 10.0 - 1);
        Assert.Equal(Math.Sqrt(1000 / 8.0) * (cycle + Math.Sin(cycle)), view.Bodies[id].Clock!.Value.Time / Second, 1e-4);
    }

    /// <summary>回るブラックホールは、角運動量の無い物体も引きずって回す。</summary>
    [Fact]
    public void Drags_a_falling_body()
    {
        var (scene, id) = Orbiting(0.9, new(6, 0, 0), Vector3D.Zero);
        using var world = new KerrWorld(scene, _ => null, () => throw new InvalidOperationException());
        for (var i = 0; i < 1500; i++)
            world.Step();
        var body = world.Look();
        var at = body.Poses[id].Position;
        var turning = Vector3D.Cross(at, body.Bodies[id].Velocity).Z / (at.X * at.X + at.Y * at.Y) * Second;
        Assert.Equal(new KerrSpace(0.9).Turning, turning, 1e-6);
    }

    /// <summary>始まる前の動きも、同じ軌道をさかのぼったものになる。</summary>
    [Fact]
    public void Past_follows_the_orbit()
    {
        var rate = new KerrSpace(0).Orbit(10, 1);
        var (scene, id) = Orbiting(0, new(10, 0, 0), new(0, 10 * rate, 0), 3e5);
        scene = scene with { View = scene.View with { FreeCamera = scene.View.FreeCamera with { Distance = 40 * unit } } };
        using var world = new KerrWorld(scene, _ => null, () => throw new InvalidOperationException());
        for (var i = 0; i < 100; i++)
            world.Step();
        var now = 100 * world.TimeStep;
        var past = world.Look().Bodies[id].Past;
        Assert.InRange(past.Length, 20, 1000);
        Assert.Equal(0, past[0].Since);
        foreach (var p in past.Take(past.Length - 1))
        {
            var (angle, at) = (rate * (now - p.Until) / Second, p.Pose.Position - p.Velocity * p.Until);
            Assert.InRange((at * (1 / unit) - new Vector3D(Math.Cos(angle), Math.Sin(angle), 0) * 10).Length, 0, 1e-6);
        }
    }

    [Fact]
    public void Rejects_a_body_faster_than_light()
    {
        var (scene, _) = Orbiting(0, new(3, 0, 0), new(0, 0.7, 0));
        Assert.Equal("dynamics.velocity", Assert.Throws<WorldException>(() => new KerrWorld(scene, _ => null, () => throw new InvalidOperationException())).Error.Property);
    }
}
