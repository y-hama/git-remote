using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>「フィックス」を入れた関節でつながった物を、一緒に動かす。3D ソフトのボーンのように、部品を掴んで姿勢を付けられる。</summary>
/// <remarks>
/// 動かない物や、空間に固定した側があれば、そこを支えとして留める。無ければ最も重い物を支えとし、関節だけでは届かない分は、支えごと付いてくる。
/// 支えの物を動かすと、つながった物の全体が、姿勢を変えずに動く。
/// </remarks>
public sealed class JointPoser
{
    /// <summary>関節が時刻0にどれだけ動いているかを表す項目。</summary>
    private const string turnStart = "turnStart", shiftStart = "shiftStart", lean = "lean";

    private readonly Scene scene;
    private readonly Guid moved;
    /// <summary>掴んだ物の部分木と一緒に動かす時の、その根。関節を掴んで、つないだ物を動かす時は null。</summary>
    private readonly Guid? carried;
    private readonly Guid[] bodies;
    private readonly SceneObject[] joints;
    private readonly PoseSolver.Link[] links;
    private readonly int grip, root;
    private readonly bool pinned;
    private readonly double size;
    private readonly Pose from;
    /// <summary>掴んだ点。</summary>
    private readonly Vector3D at;

    private JointPoser(Scene scene, Guid moved, Guid? carried, Guid[] bodies, SceneObject[] joints, PoseSolver.Link[] links, int grip, int root, bool pinned, double size)
    {
        (this.scene, this.moved, this.carried, this.bodies, this.joints, this.links) = (scene, moved, carried, bodies, joints, links);
        (this.grip, this.root, this.pinned, this.size, from) = (grip, root, pinned, size, scene.WorldPose(moved));
        at = scene.HandlePoint(moved);
    }

    public static bool IsFixed(SceneNode node) => node is SceneObject { IsFixedJoint: true };

    /// <summary>選んだ関節、選んだグループの中の関節と、選択オブジェクトにつながる関節。</summary>
    public static IReadOnlyList<Guid> Touching(Scene scene, IEnumerable<Guid> ids)
    {
        var chosen = ids.Where(scene.Nodes.ContainsKey).SelectMany(id => scene.Subtree(scene.UnifiedRoot(id) ?? id)).Select(n => n.Id).ToHashSet();
        return [.. scene.InTreeOrder().OfType<SceneObject>().Where(n => n.Trait(TraitKeys.Joint) is not null)
            .Where(n => chosen.Contains(n.Id) || Sides(scene, n) is var (a, b) && (a is { } x && chosen.Contains(x) || b is { } y && chosen.Contains(y))).Select(n => n.Id)];
    }

    /// <summary>動かない側をまとめた番号。</summary>
    private const int ground = 0;

    /// <param name="turning">向きを変える操作か。</param>
    /// <returns>一緒に動く物が無ければ null。</returns>
    public static JointPoser? Of(Scene scene, Guid moved, bool turning, Func<string, Mesh?> meshes) =>
        scene.Nodes.GetValueOrDefault(moved) is { } node ? IsFixed(node) ? OfJoint(scene, (SceneObject)node, turning, meshes) : Make(scene, moved, null, meshes) : null;

    /// <summary>関節を掴んだ時。移動では関節の付いている物を引き、回転では、支えから遠い側を回す。</summary>
    private static JointPoser? OfJoint(Scene scene, SceneObject joint, bool turning, Func<string, Mesh?> meshes)
    {
        var sides = Sides(scene, joint);
        // 空間に留めた関節を引けば、留めた所が動く。
        if (!turning && (sides.First is null || sides.Second is null))
            return Make(scene, joint.Id, null, meshes);
        if (Make(scene, joint.Id, sides.First ?? sides.Second, meshes) is not { } made)
            return null;
        if (!turning && !Held(scene, sides.First!.Value))
            return made;
        var link = Array.FindIndex(made.joints, j => j.Id == joint.Id);
        var far = link < 0 ? ground : made.Farther(link);
        return far == ground ? null : Make(scene, joint.Id, made.bodies[far], meshes);
    }

    private static (Guid? First, Guid? Second) Sides(Scene scene, SceneObject joint)
    {
        var trait = joint.Trait(TraitKeys.Joint)!;
        return (Key(trait.Reference("first")), Key(trait.Reference("second")));
        Guid? Key(Guid? id) => id is { } i ? scene.UnifiedRoot(i) ?? i : null;
    }

    private static bool Held(Scene scene, Guid body) => scene.Subtree(body).OfType<SceneObject>().Any(n => n.Trait(TraitKeys.Dynamics)?.Text("model") == "fixed");

    /// <param name="body">掴んだ関節の代わりに動かす物。関節でない物を掴んだ時は null。</param>
    private static JointPoser? Make(Scene scene, Guid moved, Guid? body, Func<string, Mesh?> meshes)
    {
        var all = scene.InTreeOrder().OfType<SceneObject>().Where(IsFixed).Select(n => (Node: n, Sides: Sides(scene, n))).Where(j => j.Sides.First != j.Sides.Second).ToArray();
        var known = all.SelectMany(j => new[] { j.Sides.First, j.Sides.Second }).OfType<Guid>().ToHashSet();
        // 「一体」グループの一部を掴んだ時は、グループの全体を動かす。グループを掴んだ時は、中の物を1つとして動かす。
        var top = body is null && scene.UnifiedRoot(moved) is { } unified && known.Contains(unified) ? unified : moved;
        var inside = body is null ? scene.Subtree(top).Select(n => n.Id).ToHashSet() : [body.Value];
        // 空間に留めた所を、一緒に動かすか。
        var anchored = body is null && all.Any(j => inside.Contains(j.Node.Id) && (j.Sides.First is null || j.Sides.Second is null));
        if (!known.Overlaps(inside) && !anchored)
            return null;

        const int own = 1;
        var bodies = new List<Guid> { Guid.Empty, body ?? top };
        var numbers = known.Where(inside.Contains).ToDictionary(k => k, _ => own);
        var links = new List<(SceneObject Node, int First, int Second)>();
        var (rest, next) = (all.ToList(), new Queue<int>([own]));
        // 動かない物の先は、たどらない。同じ床に置いた別の物まで、つながっているとはみなさない。
        while (next.TryDequeue(out var at))
            for (var i = 0; i < rest.Count; i++)
            {
                var (node, sides) = rest[i];
                var (a, b) = (Number(node, sides.First, false), Number(node, sides.Second, false));
                if (a != at && b != at)
                    continue;
                rest.RemoveAt(i--);
                if ((a = Number(node, sides.First, true)) != (b = Number(node, sides.Second, true)))
                    links.Add((node, a, b));
            }

        int Number(SceneObject joint, Guid? side, bool add)
        {
            if (side is not { } id)
                return body is null && inside.Contains(joint.Id) ? own : ground;
            if (numbers.TryGetValue(id, out var known))
                return known;
            if (!add)
                return -1;
            if (Held(scene, id))
                return numbers[id] = ground;
            bodies.Add(id);
            next.Enqueue(bodies.Count - 1);
            return numbers[id] = bodies.Count - 1;
        }

        if (links.Count == 0)
            return null;
        var sizes = bodies.Select((b, i) => i == ground ? (0, 0) : Weigh(scene, i == own && body is null ? top : b, meshes)).ToArray();
        var pinned = links.Any(l => l.First == ground || l.Second == ground);
        var heavy = pinned ? ground : anchored || Held(scene, bodies[own]) ? own : Enumerable.Range(own, bodies.Count - 1).MaxBy(i => (sizes[i].Item1, -i));
        return new(scene, moved, body is null ? top : null, [.. bodies], [.. links.Select(l => l.Node)], [.. links.Select(l => Link(scene, l.Node, l.First, l.Second))], own, heavy, pinned, sizes[own].Item2);
    }

    /// <summary>質量の目安と、大きさ。</summary>
    private static (double Mass, double Size) Weigh(Scene scene, Guid id, Func<string, Mesh?> meshes)
    {
        var (mass, low, high) = (0.0, Vector3D.One * double.PositiveInfinity, Vector3D.One * double.NegativeInfinity);
        foreach (var node in scene.Subtree(id).OfType<SceneObject>().Where(GroupShape.HasShape))
            if (BodyShape.Of(node, scene.WorldPose(node.Id), meshes) is { } shape)
            {
                var side = shape.Max - shape.Min;
                mass += side.X * side.Y * side.Z * (node.Trait(TraitKeys.Dynamics)?.Real("density") ?? 0);
                low = new(Math.Min(low.X, shape.Min.X), Math.Min(low.Y, shape.Min.Y), Math.Min(low.Z, shape.Min.Z));
                high = new(Math.Max(high.X, shape.Max.X), Math.Max(high.Y, shape.Max.Y), Math.Max(high.Z, shape.Max.Z));
            }
        return (mass, low.X <= high.X ? (high - low).Length : 0);
    }

    private static PoseSolver.Link Link(Scene scene, SceneObject node, int first, int second)
    {
        var trait = node.Trait(TraitKeys.Joint)!;
        var kind = trait.Text("kind");
        return new(kind, first, second, scene.WorldPose(node.Id), kind == "ball" ? 0 : trait.Real(kind == "slide" ? shiftStart : turnStart), Lean(trait), Range(trait));
    }

    private static (double Low, double High)? Range(Trait trait) => trait.Text("kind") switch
    {
        "hinge" when trait.Text("turnRange") == "limited" => (trait.Real("low"), trait.Real("high")),
        "ball" when trait.Text("coneRange") == "limited" => (0, trait.Real("cone")),
        "slide" when trait.Text("shiftRange") == "limited" => (trait.Real("near"), trait.Real("far")),
        _ => null,
    };

    /// <summary>玉の関節の、時刻0での、つなぐ物 1 から見たつなぐ物 2 の向き。関節の座標で表す。</summary>
    public static QuaternionD Lean(Trait trait) => trait.Vector(lean) is { Length: > 0 } v ? QuaternionD.FromAxisAngle(v, v.Length) : QuaternionD.Identity;

    private PoseSolver Solver(bool turning, int? only = null) => new(links, bodies.Length, root, grip, at, size, turning, only);

    /// <summary>関節 link がつなぐ2つの物のうち、支えから遠い側。</summary>
    private int Farther(int link)
    {
        // その関節を除いて、支えから届かない側。輪になっていれば、2つ目の物とする。
        var (reached, grown) = (new HashSet<int> { root }, true);
        while (grown)
        {
            grown = false;
            foreach (var (i, l) in links.Index())
                if (i != link && reached.Contains(l.First) != reached.Contains(l.Second))
                    grown = reached.Add(l.First) | reached.Add(l.Second);
        }
        return reached.Contains(links[link].Second) && !reached.Contains(links[link].First) ? links[link].First : links[link].Second;
    }

    /// <summary>掴んだ物を target へ向けて動かす編集。届かなければ、最も近い所まで動かす。</summary>
    /// <param name="target">目標の、ワールド座標での位置と向き。</param>
    /// <param name="spin">掴んだ点のまわりに回した時の、軸と角度。半回転を超えて回した時に、どちら回りかを伝える。</param>
    public SceneEdit To(Pose target, (Vector3D Axis, double Angle)? spin = null)
    {
        var shift = spin is null ? target.Position - from.Position : default;
        var log = PoseSolver.Log((target.Rotation * from.Rotation.Conjugate()).Normalized());
        var (axis, angle) = spin ?? (log.Length > 0 ? log.Normalized() : Vector3D.UnitZ, log.Length);
        var (slides, turns) = (shift.Length > 1e-12 * (1 + from.Position.Length), Math.Abs(angle) > 1e-12);
        var rigid = target * from.Inverse();
        if (grip == root)
            return Edit([.. bodies.Select((_, i) => i == ground ? Pose.Identity : rigid)], null);
        var solver = Solver(turns);
        solver.Go(s => new(slides || !turns ? at + shift * s : null, turns ? QuaternionD.FromAxisAngle(axis, angle * s) : null), shift.Length, turns ? angle : 0);
        Pose[] made = [.. solver.Bodies];
        // 支えが動ける時は、関節では届かない分だけ、全体が付いてくる。
        if (!pinned)
        {
            var whole = Pose.Identity;
            if (turns && !solver.Turns)
                whole = PoseSolver.About(at, QuaternionD.FromAxisAngle(axis, angle));
            if (slides)
            {
                var left = at + shift - (whole * made[grip]).Transform(at);
                // 計算の誤差だけの残りで、支えの値を汚さない。
                if (left.Length > 1e-8 * size)
                    whole = whole with { Position = whole.Position + left };
            }
            made = [.. made.Select((b, i) => i == ground ? b : whole * b)];
        }
        return Edit(made, solver);
    }

    /// <summary>関節の角度か距離を value にする編集。</summary>
    private SceneEdit Bend(int link, double value)
    {
        var solver = Solver(true, link);
        var start = links[link].Value;
        solver.Go(s => new(null, null, (link, start + (value - start) * s)), links[link].Kind == "slide" ? value - start : 0, links[link].Kind == "slide" ? 0 : value - start);
        return Edit(solver.Bodies, solver);
    }

    /// <summary>物ごとの動きを、編集に直す。ドラッグの途中の状態にも重ねて使えるように、動いていない物の配置も書く。</summary>
    private SceneEdit Edit(IReadOnlyList<Pose> motion, PoseSolver? solver)
    {
        var edits = new List<SceneEdit>();
        var now = scene;
        var top = carried;
        if (top is { } whole)
            Place(whole, motion[grip]);
        var inside = top is { } t ? scene.Subtree(t).Select(n => n.Id).ToHashSet() : [];
        for (var i = 1; i < bodies.Length; i++)
            if (!inside.Contains(bodies[i]))
                Place(bodies[i], motion[i]);
        foreach (var (k, joint) in joints.Index())
        {
            Place(joint.Id, motion[links[k].First]);
            var (value, turn) = solver?.Now(k) ?? (links[k].Value, links[k].Lean);
            var (key, set) = links[k].Kind switch
            {
                "ball" => (lean, new PropertyValue.Vector(PoseSolver.Log(turn))),
                "slide" => (shiftStart, (PropertyValue)new PropertyValue.Real(value)),
                _ => (turnStart, new PropertyValue.Real(Math.Abs(value) < 1e-14 ? 0 : value)),
            };
            edits.Add(new SceneEdit.SetProperty(joint.Id, TraitKeys.Joint, key, set));
            // 今の姿勢を保つモーターは、新しい姿勢を保つようにする。そうしないと、再生した途端に元の姿勢へ戻ってしまう。
            var trait = joint.Trait(TraitKeys.Joint)!;
            var (motor, aim) = links[k].Kind == "slide" ? ("shiftMotor", "shiftTarget") : ("turnMotor", "angle");
            if (set is PropertyValue.Real && trait.Text(motor) == "place" && Math.Abs(trait.Real(aim) - links[k].Value) < 1e-6)
                edits.Add(new SceneEdit.SetProperty(joint.Id, TraitKeys.Joint, aim, set));
        }
        return new SceneEdit.Batch([.. edits]);

        void Place(Guid id, Pose move)
        {
            // 親と一緒に、もう正しい所へ動いている物は、そのままにする。
            var world = move * scene.WorldPose(id);
            var node = now.Nodes[id];
            var local = node.Parent is { } parent && now.WorldPose(parent) != scene.WorldPose(parent) ? now.WorldPose(parent).Inverse() * world
                : move == Pose.Identity ? node.Pose : node.Parent is { } p ? now.WorldPose(p).Inverse() * world : world;
            local = local with { Rotation = local.Rotation.Normalized() };
            edits.Add(new SceneEdit.SetPose(id, local));
            now = now with { Nodes = now.Nodes.SetItem(id, node with { Pose = local }) };
        }
    }

    /// <summary>数値での配置と、関節の設定の編集に、つながった物の動きを加える。関係しない編集は、そのまま返す。</summary>
    public static SceneEdit Follow(Scene scene, SceneEdit edit, Func<string, Mesh?> meshes)
    {
        try
        {
            return Walk(ref scene, edit, meshes);
        }
        catch (SceneEditException)
        {
            // 理由は、編集を適用する所で伝える。
            return edit;
        }
    }

    private static SceneEdit Walk(ref Scene scene, SceneEdit edit, Func<string, Mesh?> meshes)
    {
        if (edit is SceneEdit.Batch batch)
        {
            var made = new List<SceneEdit>();
            foreach (var e in batch.Edits)
                made.Add(Walk(ref scene, e, meshes));
            return new SceneEdit.Batch([.. made]);
        }
        var next = SceneEditor.ApplyPart(scene, edit);
        if (edit is SceneEdit.SetPose pose && next.Nodes[pose.Id].Pose != scene.Nodes[pose.Id].Pose)
        {
            var turning = next.Nodes[pose.Id].Pose.Rotation != scene.Nodes[pose.Id].Pose.Rotation;
            if (Of(scene, pose.Id, turning, meshes) is { } poser)
                (edit, next) = Do(scene, poser.To(next.WorldPose(pose.Id)));
        }
        else if (edit is SceneEdit.SetProperty { Trait: TraitKeys.Joint } set && next.Nodes[set.Id] is SceneObject joint && IsFixed(joint))
        {
            var trait = joint.Trait(TraitKeys.Joint)!;
            if (trait.Text("kind") is not "ball" and var kind)
            {
                var key = kind == "slide" ? shiftStart : turnStart;
                var before = scene;
                var wanted = trait.Real(key);
                if (Range(trait) is var (low, high))
                    wanted = Math.Clamp(wanted, low, high);
                // 時刻0の角度を書き換えた時は、書き換える前の姿勢から動かす。
                var old = set.Property == key && IsFixed(scene.Nodes[set.Id]) ? ((SceneObject)scene.Nodes[set.Id]).Trait(TraitKeys.Joint)!.Real(key) : trait.Real(key);
                var first = new SceneEdit.Batch([edit, new SceneEdit.SetProperty(set.Id, TraitKeys.Joint, key, new PropertyValue.Real(old))]);
                if (set.Property == key)
                    (edit, next) = Do(before, first);
                if (wanted != old && Turn(Do(scene, first).Scene, joint.Id, wanted, meshes) is { } bent)
                    (edit, next) = Do(before, new SceneEdit.Batch([first, bent]));
            }
        }
        scene = next;
        return edit;

        static (SceneEdit Edit, Scene Scene) Do(Scene scene, SceneEdit edit) => (edit, SceneEditor.ApplyPart(scene, edit));
    }

    private static SceneEdit? Turn(Scene scene, Guid joint, double value, Func<string, Mesh?> meshes)
    {
        var sides = Sides(scene, (SceneObject)scene.Nodes[joint]);
        if ((sides.First ?? sides.Second) is not { } side || Make(scene, joint, side, meshes) is not { } poser)
            return null;
        var link = Array.FindIndex(poser.joints, j => j.Id == joint);
        return link < 0 ? null : poser.Bend(link, value);
    }
}
