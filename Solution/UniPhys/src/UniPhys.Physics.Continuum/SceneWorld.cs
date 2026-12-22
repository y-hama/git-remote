using System.Collections.Immutable;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>格子の細かさ。</summary>
/// <param name="CellsAcross">最も薄い弾性体の、厚さの半分あたりの格子の数。</param>
/// <param name="MaxCells">弾性体を囲む格子の数の上限。超える時は格子を粗くする。</param>
public sealed record WorldDetail(int CellsAcross, long MaxCells)
{
    public static WorldDetail For(Accelerator accelerator) => accelerator.AcceleratorType == AcceleratorType.CPU ? new(6, 60_000) : new(16, 2_000_000);
}

/// <summary>
/// シーンの物体を物理で動かす。形状と力学の両方の特性を持つ物体が対象で、他の物体は動かず、当たりもしない。
/// </summary>
/// <remarks>
/// 弾性体は GPR、剛体と「一体」グループは GPR の剛体極限で解く。
/// 弾性体への重力と、剛体と弾性体の接触はまだ解けないため、断るか、触れる直前で止めて知らせる。誤った結果を見せないためである。
/// </remarks>
public sealed class SceneWorld : IWorld
{
    /// <summary>剛体の、厚さの半分あたりの格子の数。</summary>
    private const int rigidCells = 8;
    /// <summary>1つの剛体の表面の、格子の数の上限。</summary>
    private const double maxSurface = 60_000;

    private sealed record Item(SceneObject Node, BodyShape Shape, ContinuumBody Body, bool Spins, Guid? Group);

    private readonly Item[] elastic, rigid;
    private readonly IElasticField? field;
    private readonly RigidSolver? solids;
    private readonly Vector3D gravity;
    private readonly Pose[] elasticPoses;
    private readonly (Guid Id, Pose Pose, int[] Members)[] movers;
    private readonly ConservedTotals[] first;
    private readonly double firstPotential;
    /// <summary>格子で表した弾性体の、時刻0の重心。</summary>
    private readonly Vector3D[] centers;
    private long steps;
    private (long Step, WorldView View)? seen;

    /// <param name="meshes">メッシュのファイル名から、読み込み済みのメッシュを返す。</param>
    /// <param name="createField">弾性体の解き方。省くと GPR で解く。</param>
    /// <exception cref="WorldException">物体の大きさや配置が、計算できる範囲にない。</exception>
    public SceneWorld(Scene scene, Accelerator accelerator, Func<string, Mesh?> meshes, WorldDetail? detail = null, ElasticFieldFactory? createField = null)
    {
        detail ??= WorldDetail.For(accelerator);
        var items = scene.InTreeOrder().OfType<SceneObject>().Select(n => Read(scene, n, meshes)).OfType<Item>().ToArray();
        CheckOverlap(items);
        elastic = [.. items.Where(i => i.Group is null && i.Node.Trait(TraitKeys.Dynamics)!.Text("model") == "elastic")];
        rigid = [.. items.Except(elastic)];

        gravity = scene.Gravity;
        if (elastic.Length > 0 && gravity != Vector3D.Zero)
            throw Fail(elastic[0], "は弾性体です。弾性体にかかる重力はまだ計算できないため、「変形」を剛体にするか、シーンの重力を 0 にしてください", "is elastic. Gravity on elastic bodies cannot be computed yet; make it rigid or set the scene gravity to zero");

        if (elastic.Length > 0)
        {
            var size = elastic.Min(i => i.Shape.HalfThickness) / detail.CellsAcross;
            size = Math.Max(size, Math.Cbrt(elastic.Sum(i => Volume(i.Shape)) / detail.MaxCells));
            foreach (var i in elastic)
                if (i.Shape.HalfThickness < 3 * size)
                    throw Fail(i, "は、他の弾性体に比べて小さいか薄すぎるため、同じ細かさの格子で計算できません", "is too small or thin compared with the other elastic bodies to be computed on the same grid");
            // 描画のための表面。
            Surface[] outlines = [.. elastic.Select(i => BodySurface.Of(i.Node, scene.WorldPose(i.Node.Id), meshes, size))];
            field = (createField ?? ((a, bodies, spins, h, surfaces) => new ElasticField(a, bodies, spins, h, surfaces)))(accelerator, [.. elastic.Select(i => i.Body)], [.. elastic.Select(i => i.Spins)], size, outlines);
        }
        if (rigid.Length > 0)
        {
            var sizes = rigid.Select(i =>
            {
                var side = i.Shape.Max - i.Shape.Min;
                // 式で表せる形は格子を使わない。ただし極端に薄い物体は、時間刻みが短くなりすぎる。
                if (i.Body.Exact is { } exact && (i.Body.Fixed || exact.Shape.Scale > 0.002 * exact.Shape.Radius))
                    return exact.Shape.Scale;
                var size = Math.Max(i.Shape.HalfThickness / rigidCells, Math.Sqrt(2 * (side.X * side.Y + side.Y * side.Z + side.Z * side.X) / maxSurface));
                return i.Body.Exact is null && i.Shape.HalfThickness >= 1.5 * size ? size
                    : throw Fail(i, "は、大きさの割に薄すぎるため計算できません", "is too thin for its size to be computed");
            }).ToArray();
            // 「一体」グループごとに番号を付ける。グループに入っていない剛体は、それぞれ別にする。
            var keys = rigid.Select(i => i.Group ?? i.Node.Id).ToList();
            var order = keys.Distinct().ToList();
            solids = new([.. rigid.Select(i => i.Body)], sizes, [.. keys.Select(k => order.IndexOf(k))], gravity);
            movers = [.. order.Select(id => (id, scene.WorldPose(id), Enumerable.Range(0, keys.Count).Where(k => keys[k] == id).ToArray()))];
        }
        else
            movers = [];
        elasticPoses = [.. elastic.Select(i => scene.WorldPose(i.Node.Id))];
        // 太陽系のように遅い動きだけのシーンでは、長い刻みで進める。
        TimeStep = field?.TimeStep ?? (solids is { NaturalTime: < double.PositiveInfinity and var natural } ? Math.Max(SimulationSession.IdleTimeStep, 0.01 * natural) : SimulationSession.IdleTimeStep);
        var states = field?.Look() ?? [];
        centers = [.. states.Select(s => s.Center)];
        first = [.. states.Select(s => s.Totals), .. solids?.Totals() ?? []];
        firstPotential = first.Sum(t => t.Potential) + (solids?.Attraction ?? 0);
    }

    public double TimeStep { get; }
    public LocalizedText? Halt { get; private set; }

    public void Dispose()
    {
        field?.Dispose();
        solids?.Dispose();
    }

    public void Step()
    {
        if (Halt is not null)
            return;
        field?.Step();
        solids?.Run(TimeStep);
        steps++;
        if (field?.Failed == true)
            Halt = new("計算が不安定になり、続けられません。速さや硬さの違いが大きすぎる可能性があります", "The computation became unstable and cannot continue; speeds or stiffnesses may differ too much");
        else if (Meeting() is var (a, b))
            Halt = new($"剛体の「{a}」と弾性体の「{b}」が触れました。剛体と弾性体の衝突はまだ計算できないため、ここで止めます",
                $"The rigid body \"{a}\" reached the elastic body \"{b}\". Collisions between rigid and elastic bodies cannot be computed yet, so the simulation stops here");
    }

    public WorldView Look()
    {
        if (seen is { } s && s.Step == steps)
            return s.View;
        var poses = ImmutableDictionary.CreateBuilder<Guid, Pose>();
        var bodies = ImmutableDictionary.CreateBuilder<Guid, BodyReport>();
        var states = field?.Look() ?? [];
        for (var i = 0; i < elastic.Length; i++)
        {
            var (state, t) = (states[i], states[i].Totals);
            var from = elasticPoses[i];
            // 重心の動きだけを足し、格子で表した時の重心のずれを位置に出さない。
            poses[elastic[i].Node.Id] = new(state.Center + state.Turn.Rotate(from.Position - centers[i]), (state.Turn * from.Rotation).Normalized());
            bodies[elastic[i].Node.Id] = new(t.Momentum * (1 / t.Mass), state.AngularVelocity, t.Mass, t.KineticEnergy, t.ElasticEnergy);
        }
        var surfaces = Enumerable.Range(0, elastic.Length).Where(i => states[i].Surface is not null).ToImmutableDictionary(i => elastic[i].Node.Id, i => states[i].Surface!);
        var parts = solids?.Totals() ?? [];
        for (var i = 0; i < rigid.Length; i++)
        {
            var (velocity, angular) = solids!.Speed(i);
            bodies[rigid[i].Node.Id] = new(velocity, angular, parts[i].Mass, parts[i].KineticEnergy, 0);
        }
        foreach (var (id, from, members) in movers)
        {
            poses[id] = solids!.Placement(members[0]) * from;
            if (bodies.ContainsKey(id))
                continue;
            var sum = members.Select(m => parts[m]).Aggregate((a, b) => a + b);
            bodies[id] = new(sum.Momentum * (1 / sum.Mass), solids.Speed(members[0]).Angular, sum.Mass, sum.KineticEnergy, 0);
        }
        var view = new WorldView(poses.ToImmutable(), bodies.ToImmutable(), Report([.. states.Select(x => x.Totals), .. parts]))
        {
            Surfaces = surfaces,
            Approximations = [.. Approximations(bodies.Values.Select(b => b.Velocity.Length).DefaultIfEmpty(0).Max())],
        };
        seen = (steps, view);
        return view;
    }

    private IEnumerable<Approximation> Approximations(double fastest)
    {
        const double light = 299_792_458;
        if (field is not null)
            yield return new(new($"弾性体（{elastic.Length}個）", $"Elastic bodies ({elastic.Length})"), field.Method,
                new("最も速い物体の速さ ÷ 光速", "Fastest body ÷ speed of light"), fastest / light, 0.01);
        if (rigid.Length > 0)
            yield return new(new($"剛体（{rigid.Length}個）", $"Rigid bodies ({rigid.Length})"), new("剛体極限（硬さ → ∞）", "Rigid limit (stiffness → ∞)"),
                new("最も速い物体の速さ ÷ 光速", "Fastest body ÷ speed of light"), fastest / light, 0.01);
        if (gravity != Vector3D.Zero)
            yield return new(new("一様な重力", "Uniform gravity"), new("遠くの大きな天体の引力を一様とみなす", "Pull of a large distant body taken as uniform"), new("シーンの設定", "Scene setting"));
        if (solids is { DeepestPotential: > 0 and var depth })
            yield return new(new("物体どうしの引力", "Attraction between bodies"), new("ニュートンの万有引力（弱い重力、低速）と四重極まで", "Newtonian gravity (weak field, low speed) up to the quadrupole"),
                new("重力の深さ Φ ÷ c²", "Potential Φ ÷ c²"), depth / (light * light), 1e-5);
        if (rigid.Length > 0)
            yield return new(new("剛体の接触", "Rigid contacts"), new("クーロンの摩擦と、反発係数で表した衝突", "Coulomb friction and impacts with a restitution coefficient"), new("物体の設定", "Object settings"));
        if (field is not null)
            yield return new(new("弾性体", "Elastic bodies"), new("引力と摩擦は無し", "No attraction or friction"), new("M2 で対応", "Planned for M2"));
    }

    /// <summary>保存則の破れ。運動量などは合計が 0 になることもあるので、時刻0の物体ごとの大きさの和を基準にする。</summary>
    private WorldReport Report(ConservedTotals[] now)
    {
        var cells = field?.Cells ?? 0;
        if (first.Length == 0)
            return new(0, 0, 0, 0, 0, 0, cells);
        ConservedTotals a = first.Aggregate((x, y) => x + y), b = now.Aggregate((x, y) => x + y);
        static double Ratio(double change, double scale) => scale > 0 ? change / scale : 0;
        // 時刻0で止まっていた物体は、動き出した後の大きさを基準にする。
        double Size(Func<ConservedTotals, double> of) => Math.Max(first.Sum(of), now.Sum(of));
        var (outMomentum, outAngular) = solids?.Outside ?? default;
        var (heat, potential) = (solids?.Heat ?? 0, b.Potential + (solids?.Attraction ?? 0));
        var exchanged = Math.Max(Math.Max(a.KineticEnergy + a.ElasticEnergy, b.KineticEnergy + b.ElasticEnergy), Math.Max(heat, Math.Abs(potential - firstPotential)));
        var change = b.KineticEnergy + b.ElasticEnergy + potential + heat - a.KineticEnergy - a.ElasticEnergy - firstPotential;
        return new(b.KineticEnergy, b.ElasticEnergy, b.Mass / a.Mass - 1, Ratio((b.Momentum - a.Momentum - outMomentum).Length, Size(t => t.Momentum.Length)),
            Ratio((b.AngularMomentum - a.AngularMomentum - outAngular).Length, Size(t => t.AngularMomentum.Length)), Ratio(change, exchanged), cells, field?.Particles ?? 0, potential, heat);
    }

    /// <summary>触れる直前の、剛体と弾性体の名前。</summary>
    private (string Rigid, string Elastic)? Meeting()
    {
        if (field is null || solids is null)
            return null;
        for (var r = 0; r < rigid.Length; r++)
        {
            var (center, radius) = solids.Bounds(r);
            for (var e = 0; e < elastic.Length; e++)
                if (field.Near(e, center, radius).Any(p => solids.Distance(r, p) < 0.75 * field.CellSize))
                    return (rigid[r].Node.Name, elastic[e].Node.Name);
        }
        return null;
    }

    private static Item? Read(Scene scene, SceneObject node, Func<string, Mesh?> meshes)
    {
        if (node.Trait(TraitKeys.Dynamics) is not { } dynamics || BodyShape.Of(node, scene.WorldPose(node.Id), meshes) is not { } shape)
            return null;
        var group = scene.UnifiedRoot(node.Id);
        var spin = dynamics.Vector("angularVelocity");
        var velocity = dynamics.Vector("velocity");
        // 剛体のヤング率は、触れた面の力の分け方にだけ使う。
        var material = new ElasticMaterial(dynamics.Real("density"), dynamics.Real("young"), dynamics.Real("poisson"));
        var world = scene.WorldPose(node.Id);
        var body = new ContinuumBody(material, shape.Contains, shape.Min, shape.Max, p => velocity + Vector3D.Cross(spin, p - shape.Center))
        {
            Exact = shape.Exact, Contact = new(dynamics.Real("friction"), dynamics.Real("restitution")), Fixed = dynamics.Text("model") == "fixed",
            Pivot = dynamics.Text("model") == "rigid" && dynamics.Text("support") == "pivot" ? world.Transform(dynamics.Vector("pivot")) : null,
        };
        return new(node, shape, body, spin.Length > 0, group);
    }

    private static double Volume(BodyShape s) => (s.Max.X - s.Min.X) * (s.Max.Y - s.Min.Y) * (s.Max.Z - s.Min.Z);

    private static WorldException Fail(Item item, string ja, string en) => new(new(item.Node.Id, null, new($"「{item.Node.Name}」{ja}", $"\"{item.Node.Name}\" {en}")));

    /// <summary>初めから重なっている物体は、押し合う力を決められない。触れているだけなら構わない。</summary>
    private static void CheckOverlap(Item[] items)
    {
        for (var a = 0; a < items.Length; a++)
        for (var b = a + 1; b < items.Length; b++)
        {
            var (x, y) = (items[a], items[b]);
            if (x.Body.Fixed && y.Body.Fixed || x.Group is { } g && g == y.Group)
                continue;
            var low = new Vector3D(Math.Max(x.Shape.Min.X, y.Shape.Min.X), Math.Max(x.Shape.Min.Y, y.Shape.Min.Y), Math.Max(x.Shape.Min.Z, y.Shape.Min.Z));
            var side = new Vector3D(Math.Min(x.Shape.Max.X, y.Shape.Max.X), Math.Min(x.Shape.Max.Y, y.Shape.Max.Y), Math.Min(x.Shape.Max.Z, y.Shape.Max.Z)) - low;
            if (Math.Min(side.X, Math.Min(side.Y, side.Z)) < 1e-3 * Math.Min(x.Shape.HalfThickness, y.Shape.HalfThickness))
                continue;
            const int n = 32;
            for (var i = 0; i < n * n * n; i++)
            {
                var p = low + new Vector3D(side.X * (i % n + 0.5) / n, side.Y * (i / n % n + 0.5) / n, side.Z * (i / (n * n) + 0.5) / n);
                if (x.Shape.Contains(p) && y.Shape.Contains(p))
                    throw new WorldException(new(y.Node.Id, null, new($"「{x.Node.Name}」と「{y.Node.Name}」が重なっているため、動かせません。離して置いてください",
                        $"\"{x.Node.Name}\" and \"{y.Node.Name}\" overlap; move them apart before starting")));
            }
        }
    }
}
