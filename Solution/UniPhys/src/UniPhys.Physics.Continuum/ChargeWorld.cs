using System.Collections.Immutable;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// 磁石とコイルの場の中を飛ぶ荷電粒子。粒子がシーンを横切る時間は、物体が動くよりはるかに短いので、ほかの物体は止まっているとみなす。
/// </summary>
public sealed class ChargeWorld : IWorld
{
    /// <summary>1回転、または場が変わる距離を進む間の、計算の回数。</summary>
    private const int fineness = 200;
    private const double light = Electromagnetism.LightSpeed;

    private sealed record Item(SceneObject Node, Pose Start);

    private readonly Item[] items;
    private readonly ChargedParticle[] particles;
    private readonly bool[] caught;
    private readonly BodyShape[] walls;
    private readonly CurrentLoop[] loops;
    /// <summary>帯電した、止まっている物体。</summary>
    private readonly (Attractor Source, double Volume)[] charged;
    private readonly FieldSections sections;
    /// <summary>磁石とコイルは動かないので、磁場の断面は1回だけ求める。</summary>
    private readonly Dictionary<Vector3D[], Vector3D[]> magnetic = [];
    private readonly double nearest;
    private readonly double first;
    private readonly bool others;
    private double heat, fastest, strongest;
    private long steps;
    private (long Step, WorldView View)? seen;

    /// <summary>このシーンに、飛ばす荷電粒子があるか。</summary>
    public static bool Fits(Scene scene) => scene.Nodes.Values.OfType<SceneObject>().Any(IsParticle);

    private static bool IsParticle(SceneObject node) => node.Trait(TraitKeys.Electromagnetism)?.Text("role") == "particle";

    /// <exception cref="WorldException">速さが光速以上か、磁石やコイルの形が場を求められないもの。</exception>
    public ChargeWorld(Scene scene, Func<string, Mesh?> meshes)
    {
        var objects = scene.InTreeOrder().OfType<SceneObject>().ToArray();
        items = [.. objects.Where(IsParticle).Select(n => new Item(n, scene.WorldPose(n.Id)))];
        particles = [.. items.Select(i =>
        {
            var trait = i.Node.Trait(TraitKeys.Electromagnetism)!;
            var velocity = trait.Vector("velocity");
            if (velocity.Length >= light)
                throw new WorldException(new(i.Node.Id, "electromagnetism.velocity", new($"「{i.Node.Name}」の初速度を、光速（299,792,458 m/s）より小さくしてください", $"The velocity of \"{i.Node.Name}\" must be below the speed of light (299,792,458 m/s)")));
            var (mass, charge) = Kind(trait.Text("particle"));
            return ChargedParticle.Moving(i.Start.Position, velocity, mass, charge);
        })];
        caught = new bool[items.Length];
        others = objects.Any(n => !IsParticle(n) && n.Trait(TraitKeys.Dynamics) is { } d && d.Text("model") != "fixed");
        walls = [.. objects.Where(n => !IsParticle(n)).Select(n => BodyShape.Of(n, scene.WorldPose(n.Id), meshes)).OfType<BodyShape>()];
        charged = [.. objects.Where(n => !IsParticle(n) && n.Trait(TraitKeys.Dynamics) is { } d && d.Text("model") != "fluid" && d.Real("charge") != 0)
            .Select(n => BodyShape.Of(n, scene.WorldPose(n.Id), meshes) is { } shape ? ChargeField.Spread(shape, n.Trait(TraitKeys.Dynamics)!.Real("charge")) : default).Where(c => c.Volume > 0)];
        // 電池をつないだコイルには、粒子を放つずっと前から一定の電流が流れているとみなす。
        var bodies = objects.Where(SceneMagnets.Is).Select(n =>
        {
            SceneMagnets.Check(n, BodyShape.Of(n, scene.WorldPose(n.Id), meshes)?.Exact is not null);
            return SceneMagnets.Body(0, n, scene.WorldPose(n.Id));
        }).ToArray();
        foreach (var (node, body) in objects.Where(SceneMagnets.Is).Zip(bodies))
            if (body.Circuit is { Resistance: 0, Voltage: not 0 })
                throw new WorldException(new(node.Id, null, new($"「{node.Name}」は抵抗が 0 なので、電池をつなぐと電流が決まりません", $"The current of \"{node.Name}\" is undefined; it has a battery but no resistance")));
        loops = [.. bodies.SelectMany(b => b.Circuit is not { } c ? b.Loops : c.Voltage == 0 ? [] : [.. b.Loops.Select(l => l with { Turns = l.Turns * c.Voltage / c.Resistance })])];
        nearest = walls.Select(w => w.HalfThickness).Concat(bodies.Select(b => b.Size)).DefaultIfEmpty(1).Min();
        first = Energy();
        sections = new(scene);
        TimeStep = particles.Select((_, i) => Limit(i)).Min() is var step && double.IsFinite(step) ? step : SimulationSession.IdleTimeStep;
    }

    private static (double Mass, double Charge) Kind(string particle) => particle switch
    {
        "electron" => (9.1093837139e-31, -1.602176634e-19),
        "positron" => (9.1093837139e-31, 1.602176634e-19),
        "alpha" => (6.6446573450e-27, 2 * 1.602176634e-19),
        _ => (1.67262192595e-27, 1.602176634e-19),
    };

    public double TimeStep { get; }
    public LocalizedText? Halt => null;

    public void Dispose()
    {
    }

    public void Step()
    {
        for (var left = TimeStep; left > 0;)
        {
            var limit = particles.Select((_, i) => Limit(i)).Min();
            // 残りを割り切る長さにし、最後に極端に短い刻みを残さない。
            var dt = left / Math.Max(1, Math.Ceiling(left / limit - 1e-9));
            Move(dt);
            left = left - dt > 1e-9 * TimeStep ? left - dt : 0;
        }
        steps++;
    }

    /// <summary>粒子 i の動きを追える、時間刻みの上限。</summary>
    private double Limit(int i)
    {
        var p = particles[i];
        if (caught[i])
            return double.PositiveInfinity;
        var step = double.PositiveInfinity;
        if (Magnetic(p.Position).Length is > 0 and var b)
            step = 2 * Math.PI * p.Gamma * p.Mass / (Math.Abs(p.Charge) * b) / fineness;
        if (p.Velocity.Length is > 0 and var speed && walls.Length + loops.Length > 0)
            step = Math.Min(step, 4 * nearest / speed / fineness);
        foreach (var (source, _) in charged)
        {
            var r = (p.Position - source.Center).Length;
            step = Math.Min(step, 4 * Math.Sqrt(4 * Math.PI * Electromagnetism.Permittivity * r * r * r * p.Mass / Math.Abs(p.Charge * source.Mass)) / fineness);
        }
        for (var k = 0; k < particles.Length; k++)
        {
            if (k == i || caught[k])
                continue;
            var (apart, other) = (p.Position - particles[k].Position, particles[k]);
            var r = apart.Length;
            // すれ違う時間と、電気の力で動く時間。
            var closing = (p.Velocity - other.Velocity).Length;
            if (closing > 0)
                step = Math.Min(step, 4 * r / closing / fineness);
            step = Math.Min(step, 4 * Math.Sqrt(4 * Math.PI * Electromagnetism.Permittivity * r * r * r * Math.Min(p.Mass, other.Mass) / Math.Abs(p.Charge * other.Charge)) / fineness);
        }
        return step;
    }

    private void Move(double dt)
    {
        // 電気の力は、どの粒子も刻みの真ん中の位置で求める。逆向きの力が等しくなる。
        var middle = Array.ConvertAll(particles, p => p.Position + p.Velocity * (dt / 2));
        var before = particles.ToArray();
        for (var i = 0; i < particles.Length; i++)
        {
            if (caught[i])
                continue;
            var electric = Static(middle[i]);
            for (var k = 0; k < particles.Length; k++)
                if (k != i && !caught[k])
                    electric += Electromagnetism.Coulomb(before[k].Charge, middle[i] - middle[k]);
            var magnetic = Magnetic(middle[i]);
            strongest = Math.Max(strongest, magnetic.Length);
            particles[i] = before[i].Step(_ => (electric, magnetic), dt);
            fastest = Math.Max(fastest, particles[i].Velocity.Length);
        }
        for (var i = 0; i < particles.Length; i++)
            if (!caught[i] && walls.Any(w => w.Contains(particles[i].Position)))
            {
                // 物体に当たった粒子は、そこで止まる。残っていたエネルギーは熱になる。
                var all = Energy();
                caught[i] = true;
                particles[i] = particles[i] with { Momentum = Vector3D.Zero };
                heat += all - Energy();
            }
    }

    /// <summary>帯電した物体が作る電場。</summary>
    private Vector3D Static(Vector3D at) => charged.Aggregate(Vector3D.Zero, (sum, c) => sum + ChargeField.Field(c.Source, c.Volume, at));

    private Vector3D Magnetic(Vector3D at) => CurrentLoop.Sum(loops, at);

    /// <summary>電場は粒子と帯電した物体が、磁場は磁石とコイルが作る分だけを数える。</summary>
    private Vector3D[] Field(Vector3D[] at, bool electric)
    {
        if (!electric && magnetic.TryGetValue(at, out var known))
            return known;
        var found = new Vector3D[at.Length];
        Parallel.For(0, at.Length, i =>
        {
            if (!electric)
                found[i] = Magnetic(at[i]);
            else
            {
                found[i] = Static(at[i]);
                foreach (var (k, p) in particles.Index())
                    if (!caught[k] && at[i] != p.Position)
                        found[i] += Electromagnetism.Coulomb(p.Charge, at[i] - p.Position);
            }
        });
        return electric ? found : magnetic[at] = found;
    }

    private double Potential()
    {
        var total = particles.Where((_, i) => !caught[i]).Sum(p => charged.Sum(c => ChargeField.Potential(c.Source, p.Charge, p.Position)));
        for (var a = 0; a < particles.Length; a++)
            for (var b = 0; b < a; b++)
                if (!caught[a] && !caught[b])
                    total += particles[a].Charge * particles[b].Charge / (4 * Math.PI * Electromagnetism.Permittivity * (particles[a].Position - particles[b].Position).Length);
        return total;
    }

    private double Energy() => particles.Sum(p => p.KineticEnergy) + Potential();

    public WorldView Look()
    {
        if (seen is { } s && s.Step == steps)
            return s.View;
        var kinetic = particles.Sum(p => p.KineticEnergy);
        var change = Energy() + heat - first;
        // 磁石とコイルから受けた運動量は、止まっているとみなした物体が支えるので数えない。
        var report = new WorldReport(kinetic, 0, 0, double.NaN, double.NaN, first != 0 ? change / Math.Max(Math.Abs(first), kinetic) : 0, 0, items.Length, Potential(), heat);
        var view = new WorldView(
            items.Index().ToImmutableDictionary(i => i.Item.Node.Id, i => i.Item.Start with { Position = particles[i.Index].Position }),
            items.Index().ToImmutableDictionary(i => i.Item.Node.Id, i => new BodyReport(particles[i.Index].Velocity, Vector3D.Zero, particles[i.Index].Mass, particles[i.Index].KineticEnergy, 0) { Magnetic = Magnetic(particles[i.Index].Position).Length }),
            report)
        {
            Surfaces = sections.Look(Field),
            Approximations = [.. Approximations()],
        };
        seen = (steps, view);
        return view;
    }

    private IEnumerable<Approximation> Approximations()
    {
        var count = items.Length;
        yield return new(new($"荷電粒子（{count}個）", $"Charged particles ({count})"), new("相対論の運動方程式を、量子の効果なしで解く", "Relativistic equation of motion without quantum effects"),
            new("粒子の波長 ÷ 物体の大きさ", "Wavelength of a particle ÷ size of the bodies"), particles.Where((p, i) => !caught[i] && p.Momentum.Length > 0).Select(p => 6.62607015e-34 / (p.Mass * p.Momentum.Length) / nearest).DefaultIfEmpty(0).Max(), 0.01);
        // 1回転する間に電波として失うエネルギー ÷ 運動エネルギー（シンクロトロン放射）。
        var lost = particles.Where((p, i) => !caught[i] && p.KineticEnergy > 0).Select(p =>
        {
            var (u, omega) = (p.Momentum.Length, Math.Abs(p.Charge) * strongest / (p.Mass * p.Gamma));
            return omega == 0 ? 0 : p.Charge * p.Charge * u * u * omega * p.Gamma * p.Gamma / (3 * Electromagnetism.Permittivity * light * light * light) / p.KineticEnergy;
        }).DefaultIfEmpty(0).Max();
        yield return new(new("粒子が出す電波", "Radiation from the particles"), new("失うエネルギーを省く", "Its energy loss is neglected"), new("1回転で失うエネルギー ÷ 運動エネルギー", "Energy lost per turn ÷ kinetic energy"), lost, 1e-3)
        {
            Advice = new("粒子が電波を出して失うエネルギーを無視できません。実際の円はだんだん変わります", "The energy radiated by the particles cannot be neglected; the real orbit changes gradually"),
        };
        if (count > 1)
            yield return new(new("粒子どうしの力", "Forces between particles"), new("電気の力だけ。磁気の力と、力が届くまでの遅れを省く", "Electric only; magnetic forces and the delay of light are neglected"), new("(最も速い粒子の速さ ÷ 光速)²", "(Fastest particle ÷ speed of light)²"), fastest * fastest / (light * light), 0.01)
            {
                Advice = new("粒子が速いため、粒子どうしに働く磁気の力を無視できません。磁石やコイルから受ける力は正しく計算しています", "The particles are too fast to neglect the magnetic forces between them; the forces from magnets and coils are correct"),
            };
        yield return new(new("磁石、コイル、その他の物体", "Magnets, coils and other bodies"), others ? new("止まっているとみなす。電流は一定", "Held still, with steady currents") : new("動かない。電流は一定", "Fixed, with steady currents"),
            new("粒子が飛ぶ時間は、物体が動くよりはるかに短い", "Particles cross the scene far faster than bodies move"));
        yield return new(new("粒子と物体の衝突", "Particles hitting bodies"), new("当たった所で止まり、エネルギーは熱になる", "They stop where they hit and their energy becomes heat"), new("跳ね返りや、物の中を進む動きは扱わない", "Scattering and penetration are left out"));
    }
}
