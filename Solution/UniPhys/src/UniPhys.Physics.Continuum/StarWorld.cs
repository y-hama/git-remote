using System.Collections.Immutable;
using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Continuum;

/// <summary>星団や銀河のシーン。星と暗黒物質を多くの点で表し、すべての組のニュートンの引力を足して動かす。</summary>
/// <remarks>計算は、最も大きい集まりの半径、全質量、重力定数を1とする単位で行う。</remarks>
public sealed class StarWorld : IWorld
{
    /// <summary>最も速い星が1回の計算で進む距離 ÷ 力を丸める長さの、上限。1.5 なら、銀河どうしの衝突の間のエネルギーのずれが 0.02% 以内に収まる。</summary>
    private const double stride = 1.5;
    /// <summary>時刻0より引力が深くなった時（銀河の合体など）に備える余裕。</summary>
    private const double margin = 1.5;
    /// <summary>点1つの質量がこれより軽ければ、本物の星1つとみなせる [太陽質量]。</summary>
    private const double heaviestStar = 150;

    private sealed record Item(SceneObject Node, int First, int Seen, int Dark, QuaternionD Rotation)
    {
        public int Count => Seen + Dark;
    }

    private readonly Item[] items;
    private readonly StarSolver solver;
    private readonly double length, mass, speed, softening;
    private readonly Vector3D origin;
    private readonly double firstEnergy, firstSpin;
    private readonly Vector3D firstTurn, firstMomentum;
    private long steps;
    private (long Step, WorldView View)? seen;

    public static bool Fits(Scene scene) => scene.Nodes.Values.OfType<SceneObject>().Any(n => n.Trait(TraitKeys.Stars) is not null);

    /// <exception cref="WorldException">点が多すぎるか、一緒に計算できない物がある。</exception>
    public StarWorld(Scene scene, Accelerator accelerator)
    {
        var limit = accelerator.AcceleratorType == AcceleratorType.CPU ? 40_000 : 200_000;
        var (found, points) = (new List<Item>(), new List<StarField.Point>());
        foreach (var node in scene.InTreeOrder().OfType<SceneObject>())
        {
            if (node.Trait(TraitKeys.BlackHole) is not null)
                throw new WorldException(new(node.Id, null, new($"「{node.Name}」は、星の集まりと同じシーンでは使えません。ブラックホールが星を引く計算は、まだありません", $"\"{node.Name}\" cannot be used in a scene with stars; the pull of a black hole on them is not computed yet")));
            if (node.Trait(TraitKeys.Dynamics) is not null)
                throw new WorldException(new(node.Id, null, new($"「{node.Name}」は、星の集まりと同じシーンでは動かせません。「力学」の特性を外してください", $"\"{node.Name}\" cannot move in a scene with stars; remove its Dynamics trait")));
            if (node.Trait(TraitKeys.Stars) is not { } trait)
                continue;
            var (visible, dark) = StarField.Count(trait);
            if (points.Count + visible + dark > limit)
                throw new WorldException(new(node.Id, "stars.count", new($"点が多すぎます。このデバイスでは、暗黒物質の分（銀河の円盤では、星と同じ数）も合わせて {limit:N0} 個までです", $"Too many points; this device allows {limit:N0} including those of dark matter (as many as the stars of a disk)")));
            var (pose, flow) = (scene.WorldPose(node.Id), trait.Vector("velocity"));
            found.Add(new(node, points.Count, visible, dark, pose.Rotation));
            points.AddRange(StarField.Of(node).Select(p => p with { Position = pose.Transform(p.Position), Velocity = pose.Rotation.Rotate(p.Velocity) + flow }));
        }
        items = [.. found];
        var traits = items.Select(i => i.Node.Trait(TraitKeys.Stars)!).ToArray();
        (length, mass) = (traits.Max(t => t.Real("radius")), points.Sum(p => p.Mass));
        speed = Math.Sqrt(StarField.Gravity * mass / length);
        softening = traits.Min(StarField.Softening) / length;
        // FP32 の桁を無駄にしないよう、全体の重心を原点にする。
        origin = points.Aggregate(Vector3D.Zero, (sum, p) => sum + p.Position * (p.Mass / mass));
        solver = new(accelerator, [.. points.Select(p => new Star(p.Mass / mass, (p.Position - origin) * (1 / length), p.Velocity * (1 / speed)))], softening: softening);
        tick = stride * softening / (Math.Sqrt(2 * margin * solver.Depth()) + traits.Max(t => t.Vector("velocity").Length) / speed);
        TimeStep = tick * length / speed;
        var (kinetic, potential, momentum) = solver.Totals();
        (firstEnergy, firstMomentum) = (kinetic + potential, momentum);
        (firstTurn, firstSpin) = Turning(solver.Read());
    }

    /// <summary>計算の単位での、1ステップの長さ。</summary>
    private readonly double tick;
    public double TimeStep { get; }
    public LocalizedText? Halt { get; private set; }

    public void Dispose() => solver.Dispose();

    public void Step()
    {
        if (Halt is not null)
            return;
        solver.Step(tick);
        steps++;
    }

    private static (Vector3D Sum, double Size) Turning(Star[] stars)
    {
        var (sum, size) = (Vector3D.Zero, 0.0);
        foreach (var s in stars)
        {
            var part = Vector3D.Cross(s.Position, s.Velocity) * s.Mass;
            (sum, size) = (sum + part, size + part.Length);
        }
        return (sum, size);
    }

    public WorldView Look()
    {
        if (seen is { } s && s.Step == steps)
            return s.View;
        var (stars, (kinetic, potential, momentum)) = (solver.Read(), solver.Totals());
        if (!double.IsFinite(kinetic + potential))
            Halt = new("計算が不安定になり、続けられません", "The computation became unstable and cannot continue");
        var poses = ImmutableDictionary.CreateBuilder<Guid, Pose>();
        var bodies = ImmutableDictionary.CreateBuilder<Guid, BodyReport>();
        var surfaces = ImmutableDictionary.CreateBuilder<Guid, Surface>();
        foreach (var item in items)
        {
            var (weight, place, flow, energy) = (0.0, Vector3D.Zero, Vector3D.Zero, 0.0);
            foreach (var p in stars.AsSpan(item.First, item.Count))
                (weight, place, flow, energy) = (weight + p.Mass, place + p.Position * p.Mass, flow + p.Velocity * p.Mass, energy + p.Mass * Vector3D.Dot(p.Velocity, p.Velocity) / 2);
            var bright = stars.AsSpan(item.First, item.Seen).ToArray();
            // 広がりは、見える星だけの重心から測る。
            var (middle, drift) = (Vector3D.Zero, Vector3D.Zero);
            foreach (var p in bright)
                (middle, drift) = (middle + p.Position * (1.0 / item.Seen), drift + p.Velocity * (1.0 / item.Seen));
            var half = bright.Select(p => (p.Position - middle).Length).Order().ElementAt(item.Seen / 2);
            var spread = Math.Sqrt(bright.Average(p => Vector3D.Dot(p.Velocity - drift, p.Velocity - drift)));
            poses[item.Node.Id] = new(World(place * (1 / weight)), item.Rotation);
            bodies[item.Node.Id] = new(flow * (speed / weight), Vector3D.Zero, weight * mass, energy * mass * speed * speed, 0) { Stars = new(half * length, spread * speed, bright[0].Mass * mass) };
            surfaces[item.Node.Id] = StarField.Draw(item.Node, [.. bright.Select(p => World(p.Position))]);
        }
        var (turn, spin) = Turning(stars);
        var flows = stars.Sum(p => p.Mass * p.Velocity.Length);
        var unit = mass * speed * speed;
        var view = new WorldView(poses.ToImmutable(), bodies.ToImmutable(), new(kinetic * unit, 0, 0, (momentum - firstMomentum).Length / flows, (turn - firstTurn).Length / Math.Max(spin, firstSpin),
            (kinetic + potential - firstEnergy) / Math.Max(kinetic, -potential), 0, stars.Length, potential * unit))
        {
            Surfaces = surfaces.ToImmutable(),
            Approximations = [.. Approximations(stars)],
        };
        seen = (steps, view);
        return view;
    }

    private Vector3D World(Vector3D p) => origin + p * length;

    private IEnumerable<Approximation> Approximations(Star[] stars)
    {
        const double light = Electromagnetism.LightSpeed;
        var fastest = stars.Max(p => Vector3D.Dot(p.Velocity, p.Velocity));
        yield return new(new($"星の集まり（{stars.Length:N0} 点）の重力", $"Gravity of the stars ({stars.Length:N0} points)"), new("ニュートンの万有引力。すべての組の力を、近似せずに足す", "Newtonian gravity, summed over every pair without approximation"),
            new("重力の深さ Φ ÷ c² か (速さ ÷ c)²", "Potential Φ ÷ c² or (speed ÷ c)²"), Math.Max(solver.Depth(), fastest) * speed * speed / (light * light), 1e-3)
        {
            Advice = new("重力が強く、一般相対論の効果を無視できません。質量を減らすか、半径を広げてください", "Gravity is so strong that general relativity matters; use less mass or a larger radius"),
        };
        foreach (var item in items)
        {
            var trait = item.Node.Trait(TraitKeys.Stars)!;
            var name = item.Node.Name;
            var each = trait.Real("mass") * (trait.Text("kind") == "disk" ? 1 - trait.Real("dark") : 1) / item.Seen / StarField.Sun;
            if (each <= heaviestStar)
            {
                yield return new(new($"「{name}」の星", $"Stars of \"{name}\""), new($"1つの点が1つの星。質量はどれも太陽の {each:G3} 倍とする", $"Each point is one star, all of {each:G3} suns"), new("星が一生で軽くなる効果と、星どうしの衝突は省く", "Ageing and collisions of stars are neglected"));
                continue;
            }
            // 点どうしがすれ違って向きを変える効果が積もり、点の数による偽の変化が目立ち始めるまでの時間（Binney–Tremaine の式）。
            var (r, m) = (trait.Real("radius"), trait.Real("mass"));
            var relax = item.Count / (8 * Math.Log(Math.Max(r / (softening * length), 3))) * Math.Sqrt(r * r * r / (StarField.Gravity * m));
            yield return new(new($"「{name}」の星", $"Stars of \"{name}\""), new($"1つの点が、太陽 {each:G3} 個分の星をまとめて表す", $"Each point stands for {each:G3} suns"),
                new("たった時間 ÷ 点が少ないための偽の変化が現れるまでの時間", "Time elapsed ÷ time for false changes from having few points"), solver.Time * length / speed / relax, 1)
            {
                Advice = new($"点の数が少ないため、「{name}」の形が、本物より早く変わり始めています。点を増やしてください", $"\"{name}\" changes faster than a real one because it has too few points; use more"),
            };
        }
        yield return new(new("星のすれ違い", "Close passes of stars"), new($"{softening * length / StarField.LightYear:G3} 光年より近い星どうしの力は弱める", $"The force is weakened within {softening * length / StarField.LightYear:G3} light-years"), new("近すぎる星が、計算の刻みの間に行き過ぎるのを防ぐ。近い連星は作れない", "Keeps passing stars from overshooting in one step; tight binaries cannot form"));
        yield return new(new("星と星の間のガス", "Gas between the stars"), new("省く。銀河の合体で星が新しく生まれる効果は現れない", "Neglected; no new stars form in a merger"), new("古い星団や、ガスの少ない銀河に当てはまる", "Holds for old clusters and galaxies with little gas"));
    }
}
