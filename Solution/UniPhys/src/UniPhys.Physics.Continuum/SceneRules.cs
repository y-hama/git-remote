using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>いつ。</summary>
public enum RuleWhen { Always, Near, Far, After }

/// <summary>条件。相手は、物体の番号。番号が −1 なら、空間の Point。</summary>
public readonly record struct RuleCondition(RuleWhen When, int Target, Vector3D Point, double Distance, double Time);

/// <summary>条件が成り立つと、現れるか消える。Once なら、条件が外れても戻さない。</summary>
public sealed record PresenceRule(RuleCondition Condition, bool Disappears, bool Once);

public enum RuleAction { Keep, Follow, Point }

/// <summary>相手から見て、どちら側にいるか。</summary>
public enum RuleSide { Current, Ahead, Behind }

/// <summary>条件が成り立つ間の動き。</summary>
public sealed record MotionRule(RuleCondition Condition, RuleAction Action, RuleSide Side, double Gap, Vector3D Point, double Smooth, double Speed, bool Face);

/// <summary>1つの物（一体で動くまとまり）のきまり。</summary>
/// <param name="Body">まとまりの中の、物体の番号。</param>
/// <param name="Ghost">力学の無い物。何にも当たらず、力も受けない。</param>
/// <param name="Hold">きまりが動かしていない間も、その場に止めておく。</param>
public sealed record BodyRule(int Body, PresenceRule? Presence, MotionRule? Motion, bool Ghost, bool Hold)
{
    /// <summary>「時間」の特性で、ある時刻の範囲。条件と両方が成り立つ間だけある。null なら、時刻では出入りしない。</summary>
    public Lifetime? Life { get; init; }
}

/// <summary>シーンの「条件で現れる・消える」と「条件で動く」を、たくさんの世界の計算に渡す形にする。</summary>
internal static class SceneRules
{
    /// <summary>力学のある物を条件で動かす時は、押されても動きが変わらないように、この倍だけ重くする。</summary>
    public const double Heavy = 1e4;
    /// <summary>力学の無い物の代わりに置く球の半径 [m]。</summary>
    private const double radius = 0.05;

    public static bool Ruled(SceneObject n) => n.Trait(TraitKeys.Presence) is not null || n.Trait(TraitKeys.Motion) is not null;

    public static bool Has(Scene scene) => scene.Nodes.Values.OfType<SceneObject>().Any(Ruled);

    /// <summary>きまりを読む。力学の無い物は bodies の後ろに足し、条件で動かす物体は bodies の中で書き換える。</summary>
    /// <param name="ids">bodies の順の、物体の ID。</param>
    /// <param name="keys">bodies の順の、一体で動くまとまりの ID（「一体」グループか、物体自身）。足した物も加える。</param>
    /// <param name="timed">「時間」の特性の出入りも、きまりとして扱う。物理の物体だけが対象で、「一体」グループでは全員が同じ範囲を持つ。</param>
    public static BodyRule[] Read(Scene scene, IReadOnlyList<Guid> ids, List<Guid> keys, List<ContinuumBody> bodies, bool timed = false)
    {
        bool Timed(SceneObject n) => timed && Lifetime.Of(n) != Lifetime.Always && IndexOf(ids, n.Id) >= 0;
        // 「一体」グループは、きまりを1つにまとめる。きまりを持つ物があればその物、無ければ最初の時間の物。
        var subjects = scene.InTreeOrder().OfType<SceneObject>().Where(n => Ruled(n) || Timed(n)).OrderByDescending(Ruled).ToList();
        foreach (var same in subjects.Where(n => IndexOf(ids, n.Id) >= 0).GroupBy(n => keys[IndexOf(ids, n.Id)]).Where(g => timed))
            if (Enumerable.Range(0, ids.Count).Where(i => keys[i] == same.Key).Select(i => Lifetime.Of((SceneObject)scene.Nodes[ids[i]])).Distinct().Count() > 1)
                throw Fail(same.First(), "の「一体」グループの中の物は、現れる時刻と消える時刻を同じにしてください", "shares a unified group whose members must appear and disappear at the same times");
        if (subjects.Count == 0)
            return [];
        var real = bodies.Count;
        var joined = SceneJoints.Joined(scene);
        var places = new List<(SceneObject Node, int Body, bool Ghost)>();
        foreach (var node in subjects)
        {
            var at = IndexOf(ids, node.Id);
            var key = at >= 0 ? keys[at] : node.Id;
            if (joined.Contains(key) || joined.Contains(node.Id))
                throw Ruled(node) ? Fail(node, "は、関節でつないでいるため、条件で動かせません。関節の無い物か、「一体」グループにしてください", "is jointed; only jointless bodies or unified groups can be ruled")
                    : Fail(node, "は、関節でつないでいるため、学習中は現れたり消えたりできません。「時間」の特性を外してください", "is jointed; jointed bodies cannot appear or disappear during learning");
            var first = keys.IndexOf(key);
            if (places.Any(p => keys[p.Body] == key))
            {
                if (!Ruled(node))
                    continue;
                throw Fail(node, "と同じ「一体」グループに、きまりを持つ物がほかにもあります。1つにまとめてください", "shares its unified group with another ruled object");
            }
            if (first >= 0)
            {
                places.Add((node, first, false));
                continue;
            }
            places.Add((node, bodies.Count, true));
            // 形は、計算の置き場所のためだけに使う。何にも当たらない。
            var pose = scene.WorldPose(node.Id);
            bodies.Add(new(new(1000, 1e11, 0.3), _ => false, pose.Position - Vector3D.One * radius, pose.Position + Vector3D.One * radius, _ => Vector3D.Zero) { Exact = (SolidShape.Sphere(radius), pose) });
            keys.Add(node.Id);
        }
        // 相手。まとまりに当たらなければ、中の一番重い物。物理の物が無ければ、置いた位置。
        (int Body, Vector3D Point) Target(SceneObject node, Guid? id)
        {
            if (id is not { } to || !scene.Nodes.ContainsKey(to) || to == node.Id)
                throw Fail(node, "のきまりの「相手」を選んでください", "needs a target for its rule");
            var own = IndexOf(ids, to);
            var found = keys.IndexOf(own >= 0 ? keys[own] : to);
            if (found >= 0)
                return (found, scene.WorldPose(to).Position);
            var inside = Enumerable.Range(0, real).Where(i => Within(scene, ids[i], to)).ToList();
            return inside.Count > 0 ? (inside.MaxBy(i => Mass(bodies[i])), default) : (-1, scene.WorldPose(to).Position);
        }
        RuleCondition Condition(SceneObject node, Trait t)
        {
            var when = t.Text("when") switch { "near" => RuleWhen.Near, "far" => RuleWhen.Far, "after" => RuleWhen.After, _ => RuleWhen.Always };
            var (target, point) = when is RuleWhen.Near or RuleWhen.Far ? Target(node, t.Reference("target")) : (-1, default);
            return new(when, target, point, t.Real("distance"), t.Real("time"));
        }
        // 相手は、物体を重くする前の重さで選ぶ。
        var read = places.Select(p =>
        {
            PresenceRule? presence = p.Node.Trait(TraitKeys.Presence) is { } a ? new(Condition(p.Node, a), a.Text("effect") == "disappear", a.Text("latch") == "once") : null;
            MotionRule? motion = null;
            if (p.Node.Trait(TraitKeys.Motion) is { } m)
            {
                var action = m.Text("action") switch { "follow" => RuleAction.Follow, "point" => RuleAction.Point, _ => RuleAction.Keep };
                var condition = Condition(p.Node, m);
                if (action != RuleAction.Point)
                {
                    var (target, point) = Target(p.Node, m.Reference("target"));
                    condition = condition with { Target = target, Point = point };
                }
                var side = m.Text("side") switch { "behind" => RuleSide.Behind, "current" => RuleSide.Current, _ => RuleSide.Ahead };
                motion = new(condition, action, side, m.Real("gap"), m.Vector("point"), m.Real("smooth"), m.Real("speed"), m.Text("face") == "on");
            }
            return (p.Node, p.Body, p.Ghost, Presence: presence, Motion: motion, Life: Timed(p.Node) ? Lifetime.Of(p.Node) : (Lifetime?)null);
        }).ToList();
        return [.. read.Select(p =>
        {
            var members = Enumerable.Range(0, bodies.Count).Where(i => keys[i] == keys[p.Body]).ToList();
            var still = members.Any(i => bodies[i].Fixed);
            if (members.Any(i => bodies[i].Pivot is not null))
                throw Fail(p.Node, "は、支点があるため、条件で動かせません", "has a pivot and cannot be ruled");
            // 固定した物も、現れたり動いたりできるように、計算の上では動く物にする。
            foreach (var i in members)
            {
                var material = bodies[i].Material;
                bodies[i] = bodies[i] with { Fixed = false, Material = p.Ghost || p.Motion is null && !still ? material : material with { Density = material.Density * Heavy } };
            }
            return new BodyRule(p.Body, p.Presence, p.Motion, p.Ghost, p.Ghost || still || p.Motion is not null) { Life = p.Life };
        })];
    }

    private static double Mass(ContinuumBody b) => b.Exact is { } e ? e.Shape.Volume * b.Material.Density : 0;

    private static int IndexOf(IReadOnlyList<Guid> ids, Guid id)
    {
        for (var i = 0; i < ids.Count; i++)
            if (ids[i] == id)
                return i;
        return -1;
    }

    private static bool Within(Scene scene, Guid id, Guid group)
    {
        for (Guid? at = id; at is { } node; at = scene.Nodes[node].Parent)
            if (node == group)
                return true;
        return false;
    }

    private static WorldException Fail(SceneObject node, string ja, string en) => new(new(node.Id, null, new($"「{node.Name}」{ja}", $"\"{node.Name}\" {en}")));
}
