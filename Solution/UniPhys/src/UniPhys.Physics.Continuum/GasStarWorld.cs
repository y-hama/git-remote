using System.Collections.Immutable;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Continuum;

/// <summary>気体の星が、ブラックホールの重力に引き裂かれたり、ほかの星とぶつかったりするシーン。</summary>
/// <remarks>計算は、光速と重力定数を 1、長さを、ブラックホールの重力半径（無ければ、最も大きい星の半径）とする単位で行う。</remarks>
public sealed class GasStarWorld : IWorld
{
    private const double light = Electromagnetism.LightSpeed;
    /// <summary>1ステップの長さ ÷ 星が縮むか散る時間。</summary>
    private const double share = 0.02;
    /// <summary>この軽さまでは、星がブラックホールを動かす効果を省く。</summary>
    private const double lightest = 1e-2;
    /// <summary>星の表面での重力の深さの上限。これより深いと、星自身の重力をニュートンの式で扱えない。</summary>
    private const double deepest = 1e-2;
    /// <summary>完全に電離した、水素7割とヘリウム3割の気体の、粒子1つの平均の質量 ÷ ボルツマン定数 [kg/(J/K)]。</summary>
    private const double grain = 0.61 * 1.66054e-27 / 1.380649e-23;

    private sealed record Item(SceneObject Node, GasStar Star, int First, int Count, double Stiffness);

    private readonly Item[] items;
    private readonly KerrSpace? space;
    private readonly SceneObject? home;
    private readonly Pose hole = Pose.Identity;
    /// <summary>長さの単位 [m] と、質量の単位 [kg]。</summary>
    private readonly double unit, weight;
    private readonly double tick, firstEnergy;
    private readonly GasBallSolver solver;
    private readonly GasState[] last;
    private readonly bool[] alive;
    private long steps;
    private (long Step, WorldView View)? seen;

    public static bool Fits(Scene scene) => Nodes(scene).Any();

    private static IEnumerable<SceneObject> Nodes(Scene scene) => scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.GasStar) is not null);

    /// <exception cref="WorldException">一緒に計算できない物があるか、星が重すぎる、小さすぎる、速すぎる。</exception>
    public GasStarWorld(Scene scene)
    {
        static WorldException Fail(SceneNode node, string? key, string ja, string en) => new(new(node.Id, key, new($"「{node.Name}」{ja}", $"\"{node.Name}\" {en}")));
        if (scene.InTreeOrder().OfType<SceneObject>().FirstOrDefault(n => (n.Trait(TraitKeys.Universe) ?? n.Trait(TraitKeys.Stars) ?? n.Trait(TraitKeys.Dynamics) ?? n.Trait(TraitKeys.Gas) ?? n.Trait(TraitKeys.Electromagnetism)) is not null) is { } other)
            throw Fail(other, null, "は、「気体の星」と同じシーンでは動かせません", "cannot move in a scene with stars of gas");
        var holes = scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.BlackHole) is not null).ToArray();
        if (holes.Length > 1)
            throw Fail(holes[1], null, "を計算できません。ブラックホールは、1つのシーンに1つだけ置けます", "cannot be computed; a scene can hold only one black hole");
        if (holes.Length == 1 && holes[0].Trait(TraitKeys.BlackHole)!.Text("disk") == "gas")
            throw Fail(holes[0], "blackHole.disk", "の円盤の気体の流れは、「気体の星」と一緒には計算できません。「なし」か「薄い円盤」にしてください", "cannot compute the gas flow of its disk together with a star of gas; choose none or a thin disk");
        var stars = Nodes(scene).Select(n => (Node: n, Star: GasStar.Of(n.Trait(TraitKeys.GasStar)!))).ToArray();
        if (holes.Length == 1)
        {
            home = holes[0];
            var trait = home.Trait(TraitKeys.BlackHole)!;
            (space, hole) = (new(trait.Real("spin")), scene.WorldPose(home.Id));
            unit = trait.Real("mass") * Units.GravitationalRadius;
        }
        else
            unit = stars.Max(s => s.Star.Radius);
        weight = unit / Units.GravitationalRadius;

        var (found, grains, soft) = (new List<Item>(), new List<GasGrain>(), double.MaxValue);
        foreach (var (node, star) in stars)
        {
            if (space is not null && star.Mass > lightest * weight)
                throw Fail(node, "gasStar.mass", "が重すぎます。ブラックホールの 100 分の 1 より軽くしてください", "is too heavy; make it lighter than 1/100 of the black hole");
            if (star.Mass * Units.GravitationalRadius > deepest * star.Radius)
                throw Fail(node, "gasStar.radius", "が小さすぎます。自分の重力に、一般相対論が要ります。「中性子星」を使ってください", "is too small; its own gravity needs general relativity. Use the Neutron star trait");
            var pose = scene.WorldPose(node.Id);
            var (at, velocity) = (hole.Rotation.Conjugate().Rotate(pose.Position - hole.Position) * (1 / unit), hole.Rotation.Conjugate().Rotate(star.Velocity) * (1 / light));
            var flow = Vector3D.Zero;
            if (space is { } around)
            {
                if (!(around.Radius(at) > around.Horizon + star.Radius / unit))
                    throw Fail(node, "position", "が、ブラックホールに触れています。外に出してください", "touches the black hole; move it outside");
                if (around.Rate(at, velocity) is not { } rate)
                    throw Fail(node, "gasStar.velocity", "の初速度が、その場所での光の速さ以上です。遅くするか、遠くに置いてください", "moves at or above the speed of light there; slow it down or move it out");
                var (time, move) = around.ToRegular(at, rate, velocity * rate);
                at = around.ToRegular(at);
                var (f, l) = around.Pull(at, around.Radius(at));
                flow = move + l * (f * (time + Vector3D.Dot(l, move)));
            }
            else if (Vector3D.Dot(velocity, velocity) < 1)
                flow = velocity * (1 / Math.Sqrt(1 - Vector3D.Dot(velocity, velocity)));
            else
                throw Fail(node, "gasStar.velocity", "の初速度を、光の速さより遅くしてください", "must be slower than light");
            var spin = hole.Rotation.Conjugate().Rotate(pose.Rotation.Rotate(star.Spin));
            // 遠心力が重力に近いと、つり合わずに散る。
            if (star.Spin.Length * star.Moment > 0.7)
                throw Fail(node, "gasStar.angularVelocity", $"の自転が速すぎて、赤道の気体が飛び散ります。{0.7 / star.Moment:G2} rad/s より遅くしてください", $"spins so fast that its equator flies apart; keep it below {0.7 / star.Moment:G2} rad/s");
            var ball = GasBall.Of(GasStar.Gamma, star.Count);
            var first = grains.Count;
            grains.AddRange(ball.Place(star.Mass / weight, star.Radius / unit, at, flow, spin * (unit / light), space));
            found.Add(new(node, star, first, grains.Count - first, grains[first].Stiffness));
            soft = Math.Min(soft, ball.Softening * star.Radius / unit);
        }
        if (grains.Count > 60_000)
            throw Fail(stars[^1].Node, "gasStar.count", "を加えると、粒が合わせて 6 万個を超えます。減らしてください", "makes more than 60,000 grains in all; use fewer");
        items = [.. found];
        solver = new(grains, GasStar.Gamma, soft, space);
        TimeStep = share * stars.Min(s => s.Star.Moment);
        tick = TimeStep * light / unit;
        (last, alive) = (new GasState[grains.Count], new bool[grains.Count]);
        var (gas, pull) = solver.Totals();
        firstEnergy = gas + pull;
    }

    public double TimeStep { get; }
    public LocalizedText? Halt { get; private set; }

    public void Dispose() { }

    public void Step()
    {
        if (Halt is not null)
            return;
        solver.Advance(tick);
        steps++;
    }

    public WorldView Look()
    {
        if (seen is { } s && s.Step == steps)
            return s.View;
        Array.Clear(alive);
        foreach (var (name, state) in solver.Read())
            (last[name], alive[name]) = (state, true);
        var (gas, pull) = solver.Totals();
        if (!double.IsFinite(gas + pull))
            Halt = new("計算が不安定になり、続けられません", "The computation became unstable and cannot continue");
        var poses = ImmutableDictionary.CreateBuilder<Guid, Pose>();
        var bodies = ImmutableDictionary.CreateBuilder<Guid, BodyReport>();
        var surfaces = ImmutableDictionary.CreateBuilder<Guid, Surface>();
        var (moving, warm, energy) = (0.0, 0.0, weight * light * light);
        foreach (var item in items)
        {
            var rest = new List<GasState>(item.Count);
            var heats = new List<double>(item.Count);
            for (var i = item.First; i < item.First + item.Count; i++)
                if (alive[i])
                {
                    rest.Add(last[i]);
                    heats.Add(last[i].Stiffness / item.Stiffness);
                }
            var each = item.Star.Mass / weight / item.Count;
            var (center, velocity, core, top, hot, speed, own) = (Vector3D.Zero, Vector3D.Zero, 0.0, 0.0, 0.0, 0.0, 0.0);
            if (rest.Count > 0)
            {
                foreach (var g in rest)
                {
                    var warmth = g.Stiffness * Math.Pow(g.Density, GasStar.Gamma - 1);
                    (top, hot) = (Math.Max(top, g.Density), Math.Max(hot, warmth));
                    speed += g.Mass * Vector3D.Dot(g.Velocity, g.Velocity) / 2;
                    own += g.Mass * warmth / (GasStar.Gamma - 1);
                }
                (center, velocity, core) = GasCore.Of([.. rest], GasStar.Gamma, 0.1 * item.Star.Radius / unit);
                if (core == 0)
                    (center, velocity) = (rest.Aggregate(Vector3D.Zero, (sum, g) => sum + g.Position) * (1.0 / rest.Count), rest.Aggregate(Vector3D.Zero, (sum, g) => sum + g.Velocity) * (1.0 / rest.Count));
            }
            var caught = space is null ? 0 : Math.Max(0, rest.Where(g => g.Energy < 0).Sum(g => g.Mass) - (core > 0 ? Bound(rest, center, core) : 0));
            (moving, warm) = (moving + speed, warm + own);
            poses[item.Node.Id] = new(World(center), hole.Rotation);
            bodies[item.Node.Id] = new(hole.Rotation.Rotate(velocity) * light, Vector3D.Zero, item.Star.Mass, speed * energy, own * energy)
            {
                GasStar = new(core * weight, caught * weight, (item.Count - rest.Count) * each * weight, top * weight / (unit * unit * unit), hot * light * light * grain),
            };
            surfaces[item.Node.Id] = GasStar.Draw(item.Star, [.. rest.Select(g => World(g.Position))], [.. heats]);
        }
        if (home is not null)
            surfaces[home.Id] = new(new([], [], 0), []) { Age = solver.Time };
        var change = gas + pull + solver.Lost - firstEnergy;
        var view = new WorldView(poses.ToImmutable(), bodies.ToImmutable(),
            new(moving * energy, warm * energy, 0, 0, 0, change / Math.Max(moving, -pull), 0, solver.Count, (gas + pull - moving - warm) * energy))
        {
            Surfaces = surfaces.ToImmutable(),
            Approximations = [.. Approximations()],
        };
        seen = (steps, view);
        return view;

        // まとまっている星の粒のうち、ブラックホールに捕まっている分。
        static double Bound(List<GasState> rest, Vector3D center, double core)
        {
            var (sum, bound) = (0.0, 0.0);
            foreach (var g in rest.OrderBy(g => (g.Position - center).Length))
            {
                if (sum >= core)
                    break;
                sum += g.Mass;
                bound += g.Energy < 0 ? g.Mass : 0;
            }
            return bound;
        }
    }

    /// <summary>Kerr–Schild 座標の位置を、画面に描く位置（遠くで止まっている人の座標）に直す。</summary>
    private Vector3D World(Vector3D p)
    {
        // 地平面では、遠くの人の角度が決まらない。すぐ外の値を使う。
        if (space is { } around && around.Radius(p) > around.Horizon * 1.001)
            p = around.ToWorld(p);
        return hole.Position + hole.Rotation.Rotate(p) * unit;
    }

    private IEnumerable<Approximation> Approximations()
    {
        var count = items.Sum(i => i.Count);
        yield return new(new($"星の気体（{count:N0} 粒）", $"Gas of the stars ({count:N0} grains)"), new("粒の集まりで表す（SPH）。粒の間隔より細かい渦や、薄い流れの幅は見えない", "Carried by grains (SPH); eddies and streams thinner than their spacing are not resolved"),
            new("圧力、衝撃波の熱、重力を計算する。粒を増やすと正確になる", "Pressure, shock heating and gravity are computed; more grains are more accurate"));
        if (space is not null)
            yield return new(new("ブラックホールの重力", "Gravity of the black hole"), new("一般相対論の Kerr 時空。星の重さで動く効果は省く", "Kerr spacetime of general relativity; the hole is not moved by the star"),
                new("星の質量 ÷ ブラックホールの質量", "Mass of the star ÷ mass of the hole"), items.Max(i => i.Star.Mass) / weight, lightest);
        yield return new(new("星自身の重力", "Own gravity of the stars"), new("星と一緒に動く人から見た、ニュートンの万有引力", "Newtonian gravity as seen by an observer moving with the star"),
            new("星の表面での GM ÷ (Rc²)", "GM ÷ (Rc²) at the surface"), items.Max(i => i.Star.Mass * Units.GravitationalRadius / i.Star.Radius), deepest);
        yield return new(new("光と磁場", "Light and magnetic fields"), new("省く。気体は光って冷えないので、できた円盤は本物より厚く膨らむ", "Neglected; the gas does not cool by shining, so the disk becomes thicker than a real one"),
            new("引き裂かれて散るまでは、光で失う熱はわずか。円盤になった後は、目安とする", "Little heat is lost as light until the star is torn apart; take the later disk as a rough guide"));
        yield return new(new("星の中のつくり", "Structure of the stars"), new("圧力が密度の 5/3 乗に比例する球（ポリトロープ）", "Sphere whose pressure is proportional to density to the power 5/3 (polytrope)"),
            new("太陽の半分より軽い星に近い。太陽ほどの星は、もっと中心に重さが集まり、引き裂かれにくい", "Close to stars below half a solar mass; a star like the Sun is more concentrated and harder to tear"));
    }
}
