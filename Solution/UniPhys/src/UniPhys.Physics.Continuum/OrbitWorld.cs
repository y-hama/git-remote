using System.Collections.Immutable;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// 離れて回り合う天体のシーン。ニュートンの引力に、一般相対論の1次の効果（軌道の向きの回転、時計のずれ、自転による空間の引きずり）と、重力波を出す反作用を加えて解く。
/// </summary>
public sealed class OrbitWorld : IWorld
{
    /// <summary>引力の深さ ÷ c² がこれより大きい時に、このソルバを使う。地球のまわりの人工衛星で 2×10⁻¹⁰。</summary>
    public const double Shallowest = 1e-10;
    /// <summary>引力の深さ ÷ c² か、(速さ ÷ c)² がこれを超えると、省いた次の次数の効果が大きすぎて続けられない。</summary>
    private const double deepest = 0.05;
    /// <summary>最も短い周期 ÷ 2π の間の、計算の回数の下限。</summary>
    private const double fineness = 15;
    /// <summary>通った道に残す点の数と、1周の間に残す数。</summary>
    private const int longest = 3000, dots = 120;
    private const double light = Electromagnetism.LightSpeed;

    private sealed class Item(SceneObject node, Pose start, double radius, double mass, Vector3D angular)
    {
        public SceneObject Node => node;
        public Pose Start => start;
        public double Radius => radius;
        /// <summary>一様な球の慣性モーメント。</summary>
        public double Inertia => 0.4 * mass * radius * radius;
        public GravityBody Body => new(mass, start.Position, node.Trait(TraitKeys.Dynamics)!.Vector("velocity"), angular * Inertia);
        public Vector3D Axis { get; } = angular.Length > 0 ? angular.Normalized() : Vector3D.Zero;
        public QuaternionD Rotation = start.Rotation;
        /// <summary>最も強く引く相手。</summary>
        public int Partner;
        /// <summary>前に近点を通った時の、相手から見た向き。</summary>
        public Vector3D? Nearest;
        public double Turned, Radial;
        public readonly List<Vector3D> Path = [];
        public double DotTime, NextDot, Dot;
    }

    private readonly Item[] items;
    private readonly PostNewtonianSolver solver;
    private readonly (Vector3D Momentum, double Energy) first;
    private readonly double size;
    private double sent;
    private long steps;
    private (long Step, WorldView View)? seen;

    /// <summary>動く物体が、離れて回り合う球だけで、一般相対論の効果を数えられるシーンか。</summary>
    public static bool Fits(Scene scene)
    {
        if (scene.Scale == SceneScale.Micro || scene.Gravity != Vector3D.Zero)
            return false;
        var nodes = scene.Nodes.Values.OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Dynamics) is not null && n.Trait(TraitKeys.Shape) is not null).ToArray();
        if (nodes.Length < 2 || scene.Nodes.Values.OfType<SceneObject>().Any(n => n.Trait(TraitKeys.Gas) is not null) || nodes.Any(n => !Rolls(n) || scene.UnifiedRoot(n.Id) is not null))
            return false;
        var items = nodes.Select(n => Of(scene, n)).ToArray();
        var deep = 0.0;
        for (var a = 0; a < items.Length; a++)
            for (var b = 0; b < a; b++)
            {
                var (x, y) = (items[a].Body, items[b].Body);
                var (nearest, r) = (Nearest(x, y), (x.Position - y.Position).Length);
                // 途中でぶつかる組があれば、衝突を解けるソルバに任せる。
                if (nearest <= items[a].Radius + items[b].Radius)
                    return false;
                deep = Math.Max(deep, PostNewtonianSolver.Gravity * Math.Max(x.Mass, y.Mass) / (r * light * light));
            }
        return deep > Shallowest;

        static bool Rolls(SceneObject n) => n.Trait(TraitKeys.Shape)!.Text("kind") == "sphere" && n.Scale is { } s && s.X == s.Y && s.Y == s.Z && n.Trait(TraitKeys.Dynamics)!.Text("model") is "auto" or "rigid"
            && n.Trait(TraitKeys.Dynamics)!.Vector("thrust") == Vector3D.Zero && n.Trait(TraitKeys.Heat) is null && n.Trait(TraitKeys.Electromagnetism) is null;
    }

    private static Item Of(Scene scene, SceneObject node)
    {
        var (dynamics, radius) = (node.Trait(TraitKeys.Dynamics)!, node.Trait(TraitKeys.Shape)!.Real("radius") * node.Scale.X);
        return new(node, scene.WorldPose(node.Id), radius, dynamics.Real("density") * 4 / 3 * Math.PI * radius * radius * radius, dynamics.Vector("angularVelocity"));
    }

    /// <summary>2つだけで引き合う時の、最も近づく距離。離れていく時は、今の距離。</summary>
    private static double Nearest(GravityBody a, GravityBody b)
    {
        var (r, v, gm) = (a.Position - b.Position, a.Velocity - b.Velocity, PostNewtonianSolver.Gravity * (a.Mass + b.Mass));
        var spin = Vector3D.Cross(r, v);
        var (h2, energy) = (Vector3D.Dot(spin, spin), Vector3D.Dot(v, v) / 2 - gm / r.Length);
        return energy >= 0 && Vector3D.Dot(r, v) >= 0 ? r.Length : h2 / (gm * (1 + Math.Sqrt(Math.Max(0, 1 + 2 * energy * h2 / (gm * gm)))));
    }

    /// <exception cref="WorldException">重力が強すぎるか、物体が速すぎる。</exception>
    public OrbitWorld(Scene scene)
    {
        items = [.. scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Dynamics) is not null && n.Trait(TraitKeys.Shape) is not null).Select(n => Of(scene, n))];
        var bodies = items.Select(i => i.Body).ToArray();
        foreach (var (item, body) in items.Zip(bodies))
            if (body.Velocity.Length >= 0.2 * light)
                throw new WorldException(new(item.Node.Id, "dynamics.velocity", new($"「{item.Node.Name}」の初速度が大きすぎます。重力で引き合う天体は、光速の 0.2 倍より遅い時だけ計算できます", $"\"{item.Node.Name}\" is too fast; attracting bodies can be computed only below 0.2 of the speed of light")));
        solver = new(bodies, radiation: true);
        if (solver.Strength >= deepest)
            throw new WorldException(new(items[0].Node.Id, null, new("天体どうしが近すぎて、重力が強すぎます。間隔を広げるか、質量を小さくしてください", "The bodies are too close and their gravity too strong; move them apart or make them lighter")));
        TimeStep = double.PositiveInfinity;
        for (var a = 0; a < items.Length; a++)
        {
            var (strongest, gm) = (0.0, 0.0);
            for (var b = 0; b < items.Length; b++)
                if (a != b)
                {
                    var (r, both) = ((bodies[a].Position - bodies[b].Position).Length, PostNewtonianSolver.Gravity * (bodies[a].Mass + bodies[b].Mass));
                    TimeStep = Math.Min(TimeStep, Math.Sqrt(Math.Pow(Nearest(bodies[a], bodies[b]), 3) / both) / fineness);
                    if (bodies[b].Mass / (r * r) is var pull && pull > strongest)
                        (strongest, items[a].Partner, gm) = (pull, b, both);
                }
            var (at, v) = Relative(solver, a);
            items[a].Radial = Vector3D.Dot(at, v);
            // 軌道の長半径から周期を求める。離れていく時は、今の距離で代える。
            var half = 1 / (2 / at.Length - Vector3D.Dot(v, v) / gm);
            // 星が軌道よりはるかに小さくても見えるよう、点の大きさは軌道に合わせる。
            items[a].Dot = Math.Min(items[a].Radius, 0.003 * (half > 0 ? half : at.Length));
            items[a].DotTime = 2 * Math.PI * Math.Sqrt(Math.Pow(half > 0 ? half : at.Length, 3) / gm) / dots;
            // 初めから近点にいる時は、そこから数える。
            if (Math.Abs(items[a].Radial) < 1e-9 * at.Length * v.Length && Vector3D.Dot(v, v) * at.Length > gm * (1 + 1e-6))
                items[a].Nearest = at.Normalized();
        }
        first = solver.Totals();
        size = bodies.Sum(b => b.Mass * b.Velocity.Length);
    }

    public double TimeStep { get; }
    public LocalizedText? Halt { get; private set; }

    public void Dispose()
    {
    }

    private (Vector3D At, Vector3D Velocity) Relative(PostNewtonianSolver solver, int a)
    {
        var (own, other) = (solver.Bodies[a], solver.Bodies[items[a].Partner]);
        return (own.Position - other.Position, own.Velocity - other.Velocity);
    }

    public void Step()
    {
        if (Halt is not null)
            return;
        // 重力波を出して近づくと、回る周期が短くなる。その分だけ細かく分ける。
        var parts = Math.Clamp((int)Math.Ceiling(TimeStep * fineness * 0.7 / solver.ShortestTime), 1, 1000);
        for (var i = 0; i < parts; i++)
        {
            var dt = TimeStep / parts;
            var before = solver.WavePower();
            solver.Step(dt);
            sent += (before + solver.WavePower()) / 2 * dt;
            for (var a = 0; a < items.Length; a++)
                Follow(a, dt);
        }
        steps++;
        for (var a = 0; a < items.Length; a++)
            for (var b = 0; b < a; b++)
                if ((solver.Bodies[a].Position - solver.Bodies[b].Position).Length <= items[a].Radius + items[b].Radius)
                    Halt = new($"「{items[b].Node.Name}」と「{items[a].Node.Name}」がぶつかりました。合体した後は、まだ計算できません", $"\"{items[b].Node.Name}\" and \"{items[a].Node.Name}\" collided; what follows cannot be computed yet");
        if (Halt is null && solver.Strength >= deepest)
            Halt = new("天体が近づきすぎて、重力が強くなりました。この先は、1次の一般相対論では正しく計算できません", "The bodies are too close; their gravity is too strong for first-order general relativity");
    }

    /// <summary>自転、近点の向き、通った道を、1ステップ分進める。</summary>
    private void Follow(int a, double dt)
    {
        var item = items[a];
        var spin = solver.Bodies[a].Spin * (item.Inertia > 0 ? 1 / item.Inertia : 0);
        if (spin.Length > 0)
            item.Rotation = (QuaternionD.FromAxisAngle(spin, spin.Length * dt) * item.Rotation).Normalized();
        var (at, v) = Relative(solver, a);
        var radial = Vector3D.Dot(at, v);
        if (item.Radial < 0 && radial >= 0)
        {
            // 近点を通り過ぎた。通った瞬間まで戻して、向きを正確に測る。
            var back = new PostNewtonianSolver(solver.Bodies);
            var gm = PostNewtonianSolver.Gravity * (solver.Bodies[a].Mass + solver.Bodies[item.Partner].Mass);
            for (var i = 0; i < 6; i++)
            {
                (at, v) = Relative(back, a);
                var rate = Vector3D.Dot(v, v) - gm / at.Length;
                if (rate <= 0)
                    break;
                back.Step(Math.Clamp(-Vector3D.Dot(at, v) / rate, -dt, dt));
            }
            (at, v) = Relative(back, a);
            var now = at.Normalized();
            if (item.Nearest is { } last)
            {
                var cross = Vector3D.Cross(last, now);
                item.Turned += Math.Atan2(Math.CopySign(cross.Length, Vector3D.Dot(cross, Vector3D.Cross(at, v))), Vector3D.Dot(last, now));
            }
            item.Nearest = now;
        }
        item.Radial = radial;
        if (item.Node.Trait(TraitKeys.Dynamics)!.Text("trail") == "dots" && solver.Time >= item.NextDot)
        {
            item.NextDot = solver.Time + item.DotTime;
            item.Path.Add(solver.Bodies[a].Position);
            if (item.Path.Count > longest)
                item.Path.RemoveAt(0);
        }
    }

    public WorldView Look()
    {
        if (seen is { } s && s.Step == steps)
            return s.View;
        var (momentum, energy) = solver.Totals();
        var kinetic = solver.Bodies.Sum(b => b.Mass * Vector3D.Dot(b.Velocity, b.Velocity) / 2);
        var power = solver.WavePower();
        var surfaces = items.Index().Where(i => i.Item.Path.Count > 0).ToImmutableDictionary(i => i.Item.Node.Id, i =>
            new Surface(new([], [], 0), [solver.Bodies[i.Index].Position, .. i.Item.Path]) { Balls = [new(1, i.Item.Radius), new(i.Item.Path.Count, i.Item.Dot)] });
        var view = new WorldView(
            items.Index().ToImmutableDictionary(i => i.Item.Node.Id, i => new Pose(solver.Bodies[i.Index].Position, i.Item.Rotation)),
            items.Index().ToImmutableDictionary(i => i.Item.Node.Id, i => Report(i.Index, power)),
            new(kinetic, 0, 0, size > 0 ? (momentum - first.Momentum).Length / size : 0, double.NaN, first.Energy != 0 ? (energy + sent - first.Energy) / Math.Abs(first.Energy) : 0, 0, PotentialEnergy: energy - kinetic, Heat: sent))
        {
            Surfaces = surfaces,
            Approximations = [.. Approximations(power)],
        };
        seen = (steps, view);
        return view;
    }

    private BodyReport Report(int a, double power)
    {
        var (item, body) = (items[a], solver.Bodies[a]);
        var (r, v) = Relative(solver, a);
        var gm = PostNewtonianSolver.Gravity * (body.Mass + solver.Bodies[item.Partner].Mass);
        var shape = Vector3D.Cross(v, Vector3D.Cross(r, v)) * (1 / gm) - r.Normalized();
        var angular = body.Spin * (item.Inertia > 0 ? 1 / item.Inertia : 0);
        var tilt = item.Axis != Vector3D.Zero ? Math.Atan2(Vector3D.Cross(item.Axis, angular).Length, Vector3D.Dot(item.Axis, angular)) : 0;
        return new(body.Velocity, angular, body.Mass, body.Mass * Vector3D.Dot(body.Velocity, body.Velocity) / 2, 0)
        {
            Orbit = new(solver.ClockDelays[a], r.Length, shape.Length, item.Turned, tilt, power),
        };
    }

    private IEnumerable<Approximation> Approximations(double power)
    {
        yield return new(new($"天体（{items.Length}個）の重力", $"Gravity of the bodies ({items.Length})"), new("一般相対論の1次の近似（1PN）と、自転による空間の引きずり", "First post-Newtonian order of general relativity, with frame dragging by spins"),
            new("重力の深さ Φ ÷ c² か (速さ ÷ c)²", "Potential Φ ÷ c² or (speed ÷ c)²"), solver.Strength, 0.01)
        {
            Advice = new("重力が強いため、省いた2次の効果を無視できません。軌道の回転と時計のずれは、実際より 10% ほど違うことがあります", "Gravity is strong; the neglected second-order effects may change the turning of the orbit and the clocks by about 10%"),
        };
        yield return new(new("重力波", "Gravitational waves"), new("出したエネルギーの分だけ、2つずつの組ごとに軌道を縮める。波が他の物を揺らす効果は省く", "Each pair of orbits shrinks by the energy sent out; the waves do not shake other bodies"), new($"今出ている電力 {power:G3} W", $"Power now sent out: {power:G3} W"));
        yield return new(new("天体の形", "Shapes of the bodies"), new("変形しない球とみなす。潮の満ち引きで変形する効果は省く", "Rigid spheres; tides are neglected"), new("最も大きい半径 ÷ 間隔の3乗", "(Largest radius ÷ distance)³"),
            items.Index().Max(i => Math.Pow(Math.Max(i.Item.Radius, items[i.Item.Partner].Radius) / Relative(solver, i.Index).At.Length, 3)), 0.01)
        {
            Advice = new("天体が近いため、互いの潮汐で変形する効果を無視できません", "The bodies are too close to neglect their tides"),
        };
        yield return new(new("時計", "Clocks"), new("遠くで止まっている時計との差。天体の表面での、自分の重力による遅れは含まない", "Compared with a distant clock at rest; the delay by the body's own gravity on its surface is left out"), new("天体の中心とともに動く時計とみなす", "A clock moving with the center of the body"));
    }
}
