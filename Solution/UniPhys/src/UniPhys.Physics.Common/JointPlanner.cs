using System.Collections.Immutable;
using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>選択オブジェクトを関節でつなぐ時の、相手、位置、軸を、形から決める。</summary>
public static class JointPlanner
{
    /// <summary>関節で動く、1つの物体か「一体」グループ。</summary>
    private sealed class Part
    {
        public required Guid Key { get; init; }
        public required List<Piece> Pieces { get; init; }
        public bool Fixed => Pieces.Any(p => p.Fixed);
        public Vector3D Center => Middle(Pieces.Select(p => (p.Shape.Center, Volume(p.Shape))));
        private static double Volume(BodyShape s) => (s.Max.X - s.Min.X) * (s.Max.Y - s.Min.Y) * (s.Max.Z - s.Min.Z);
    }

    private sealed class Piece(SceneObject node, Pose pose, BodyShape shape, Func<string, Mesh?> meshes)
    {
        private (Vector3D At, double Area)[]? surface;

        public SceneObject Node => node;
        public Pose Pose => pose;
        public BodyShape Shape => shape;
        public bool Fixed => node.Trait(TraitKeys.Dynamics)!.Text("model") == "fixed";
        public double Size => (shape.Max - shape.Min).Length;

        /// <summary>ほかの2辺より 1.5 倍以上長い辺の向き。そういう辺が無ければ null。</summary>
        public Vector3D? Long
        {
            get
            {
                var own = BodyShape.Of(node, Pose.Identity, meshes)!;
                var side = own.Max - own.Min;
                var sides = new[] { (side.X, Vector3D.UnitX), (side.Y, Vector3D.UnitY), (side.Z, Vector3D.UnitZ) }.OrderByDescending(a => a.Item1).ToArray();
                return sides[0].Item1 >= 1.5 * sides[1].Item1 ? pose.Rotation.Rotate(sides[0].Item2) : null;
            }
        }

        /// <summary>表面を覆う小さな三角形の、中心と面積。</summary>
        public (Vector3D At, double Area)[] Surface => surface ??= Cover();

        private (Vector3D, double)[] Cover()
        {
            var side = shape.Max - shape.Min;
            var made = BodySurface.Of(node, pose, meshes, Math.Max(side.X, Math.Max(side.Y, side.Z)) / 24);
            var all = made.Layout.Triangles.Select(t => (A: made.Vertices[t.A], B: made.Vertices[t.B], C: made.Vertices[t.C]))
                .Select(t => ((t.A + t.B + t.C) * (1.0 / 3), Vector3D.Cross(t.B - t.A, t.C - t.A).Length / 2)).ToArray();
            // 細かいメッシュでは、等しい間隔で抜き出す。
            const int most = 6000;
            return all.Length <= most ? all : [.. Enumerable.Range(0, most).Select(i => all[(int)((long)i * all.Length / most)])];
        }
    }

    /// <summary>2つの物体が最も近い所。</summary>
    /// <param name="Gap">すき間。触れているか重なっていれば 0。</param>
    /// <param name="Area">触れているか、重なっている所の広さ。</param>
    private sealed record Meeting(Part A, Part B, Piece First, Piece Second, double Gap, double Area, Vector3D Point);

    /// <param name="ids">つなぐ物。1つなら最も近い物と、2つ以上なら隣り合う物どうしを、グループなら中の隣り合う物どうしをつなぐ。</param>
    /// <param name="kind">関節の種類。特性「関節」の kind の値。</param>
    /// <param name="name">関節の名前。後ろに番号を付ける。</param>
    /// <param name="meshes">メッシュのファイル名から、読み込み済みのメッシュを返す。</param>
    /// <returns>関節を加える編集と、加える関節の ID。</returns>
    /// <exception cref="SceneEditException">つなぐ相手が無い。</exception>
    public static (SceneEdit Edit, ImmutableArray<Guid> Joints) Connect(Scene scene, IReadOnlyList<Guid> ids, string kind, string name, Func<string, Mesh?> meshes)
    {
        var all = Parts(scene, meshes);
        var chosen = ids.Where(scene.Nodes.ContainsKey).SelectMany(scene.Subtree).Select(n => scene.UnifiedRoot(n.Id) ?? n.Id).ToHashSet();
        var picked = all.Where(p => chosen.Contains(p.Key)).ToArray();
        if (picked.Length == 0)
            throw Fail("「形状」と「力学」を持つ、流体でも弾性体でもない物を選んでください", "Select objects with a shape and dynamics that are neither fluid nor elastic");

        var root = all.ToDictionary(p => p.Key, p => p.Key);
        Guid Root(Guid k) => root[k] == k ? k : root[k] = Root(root[k]);
        foreach (var joint in scene.Nodes.Values.OfType<SceneObject>().Select(n => n.Trait(TraitKeys.Joint)).OfType<Trait>())
            if (joint.Reference("first") is { } a && joint.Reference("second") is { } b && Key(a) is { } x && Key(b) is { } y)
                root[Root(x)] = Root(y);
        Guid? Key(Guid id) => scene.Nodes.ContainsKey(id) && (scene.UnifiedRoot(id) ?? id) is var k && root.ContainsKey(k) ? k : null;

        var meetings = new List<Meeting>();
        if (picked.Length == 1)
        {
            // 床や壁より、動く物を先に選ぶ。
            var own = picked[0];
            var near = all.Where(p => p != own && Root(p.Key) != Root(own.Key) && !(p.Fixed && own.Fixed)).Select(p => Meet(own, p)).ToList();
            var best = near.Where(m => !Other(m).Fixed && m.Gap <= 0.25 * own.Pieces.Max(p => p.Size)).DefaultIfEmpty().MinBy(m => (m?.Gap, -m?.Area))
                ?? near.MinBy(m => (m.Gap, -m.Area))
                ?? throw Fail("つなぐ相手の物がありません。2つの物を選ぶか、近くに物を置いてください", "There is nothing to join it to. Select two objects, or place another one nearby");
            meetings.Add(best);
            Part Other(Meeting m) => m.A == own ? m.B : m.A;
        }
        else
        {
            // すき間の小さい順につなぐ。もうつながっている物どうしはつながないので、輪にはならない。
            var pairs = new List<Meeting>();
            for (var i = 0; i < picked.Length; i++)
            for (var j = i + 1; j < picked.Length; j++)
                if (!(picked[i].Fixed && picked[j].Fixed) && (picked.Length == 2 || Apart(picked[i], picked[j]) <= Reach(picked[i], picked[j])))
                    pairs.Add(Meet(picked[i], picked[j]));
            foreach (var m in pairs.Where(m => picked.Length == 2 || m.Gap <= Reach(m.A, m.B)).OrderBy(m => m.Gap).ThenByDescending(m => m.Area))
            {
                if (Root(m.A.Key) == Root(m.B.Key))
                    continue;
                root[Root(m.A.Key)] = Root(m.B.Key);
                meetings.Add(m);
            }
            if (meetings.Count == 0)
                throw pairs.Count > 0 ? Fail("もう関節でつながっています", "They are already joined")
                    : Fail("隣り合う物がありません。つなぐ物どうしを近づけるか、2つだけ選んでください", "No neighboring objects. Move them closer, or select just two");
        }

        var used = scene.Nodes.Values.Select(n => n.Name).ToHashSet();
        var edits = new List<SceneEdit>();
        var made = ImmutableArray.CreateBuilder<Guid>();
        foreach (var m in meetings)
        {
            var (first, second) = Order(m, scene);
            var number = Enumerable.Range(1, int.MaxValue).First(i => !used.Contains($"{name}{i:00}"));
            used.Add($"{name}{number:00}");
            var (id, parent) = (Guid.NewGuid(), Shared(scene, first.Node.Id, second.Node.Id));
            var (point, axis) = Place(kind, m, first, second);
            var world = new Pose(point, Facing(axis));
            made.Add(id);
            edits.Add(new SceneEdit.AddObject(id, $"{name}{number:00}", parent, [TraitKeys.Joint]));
            edits.Add(new SceneEdit.SetPose(id, parent is { } p ? scene.WorldPose(p).Inverse() * world : world));
            edits.Add(new SceneEdit.SetProperty(id, TraitKeys.Joint, "kind", new PropertyValue.Text(kind)));
            edits.Add(new SceneEdit.SetProperty(id, TraitKeys.Joint, "first", new PropertyValue.Reference(first.Node.Id)));
            edits.Add(new SceneEdit.SetProperty(id, TraitKeys.Joint, "second", new PropertyValue.Reference(second.Node.Id)));
        }
        return (new SceneEdit.Batch([.. edits]), made.ToImmutable());
    }

    /// <summary>グループの物体を、関節でつながれた物ごとに分ける。関節の付いていない物は、最も近い部分に含める。</summary>
    /// <param name="joined">関節がつなぐ、物か「一体」グループ。</param>
    internal static (Guid Key, List<SceneObject> Nodes)[] Divide(Scene scene, IReadOnlySet<Guid> joined, Func<string, Mesh?> meshes)
    {
        var parts = scene.InTreeOrder().OfType<SceneObject>().Where(GroupShape.HasShape)
            .Select(n => (Key: scene.UnifiedRoot(n.Id) ?? n.Id, Piece: new Piece(n, scene.WorldPose(n.Id), BodyShape.Of(n, scene.WorldPose(n.Id), meshes)!, meshes)))
            .GroupBy(p => p.Key).Select(g => new Part { Key = g.Key, Pieces = [.. g.Select(p => p.Piece)] }).ToArray();
        var made = parts.Where(p => joined.Contains(p.Key)).ToDictionary(p => p.Key, p => new List<Part> { p });
        if (joined.FirstOrDefault(k => !made.ContainsKey(k)) is var lost && lost != default)
            throw new MeshFormatException(new($"関節がつなぐ「{scene.Nodes[lost].Name}」に、形がありません", $"\"{scene.Nodes[lost].Name}\", joined by a joint, has no shape"));
        // 近い物から順に加える。いくつかの物を挟んで触れている物も、触れている側に入る。
        var rest = parts.Where(p => !joined.Contains(p.Key))
            .ToDictionary(p => p, p => made.Select(m => (m.Key, Near: Rank(Meet(p, m.Value[0])))).MinBy(m => m.Near));
        while (rest.Count > 0)
        {
            var (next, to) = rest.MinBy(r => r.Value.Near);
            rest.Remove(next);
            made[to.Key].Add(next);
            foreach (var other in rest.Keys.ToArray())
                if (Rank(Meet(other, next)) is var near && near.CompareTo(rest[other].Near) < 0)
                    rest[other] = (to.Key, near);
        }
        return [.. made.Select(m => (m.Key, m.Value.SelectMany(p => p.Pieces).Select(p => p.Node).ToList()))];

        static (double, double) Rank(Meeting m) => (m.Gap, -m.Area);
    }

    private static Part[] Parts(Scene scene, Func<string, Mesh?> meshes)
    {
        var pieces = new List<(Guid Key, Piece Piece)>();
        foreach (var node in scene.InTreeOrder().OfType<SceneObject>())
        {
            var group = scene.UnifiedRoot(node.Id);
            if (node.Trait(TraitKeys.Dynamics)?.Text("model") is not { } model || model == "fluid" || model == "elastic" && group is null)
                continue;
            var pose = scene.WorldPose(node.Id);
            if (BodyShape.Of(node, pose, meshes) is { } shape)
                pieces.Add((group ?? node.Id, new(node, pose, shape, meshes)));
        }
        return [.. pieces.GroupBy(p => p.Key).Select(g => new Part { Key = g.Key, Pieces = [.. g.Select(p => p.Piece)] })];
    }

    /// <summary>隣り合うとみなすすき間の上限。</summary>
    private static double Reach(Part a, Part b) => 0.15 * Math.Min(a.Pieces.Max(p => p.Size), b.Pieces.Max(p => p.Size));

    /// <summary>囲む直方体どうしの距離。</summary>
    private static double Apart(Part a, Part b) => a.Pieces.SelectMany(p => b.Pieces.Select(q => Apart(p.Shape, q.Shape))).Min();

    private static double Apart(BodyShape a, BodyShape b)
    {
        static double Side(double low, double high, double from, double to) => Math.Max(0, Math.Max(from - high, low - to));
        return new Vector3D(Side(a.Min.X, a.Max.X, b.Min.X, b.Max.X), Side(a.Min.Y, a.Max.Y, b.Min.Y, b.Max.Y), Side(a.Min.Z, a.Max.Z, b.Min.Z, b.Max.Z)).Length;
    }

    private static Meeting Meet(Part a, Part b)
    {
        Meeting? best = null;
        foreach (var (p, q) in a.Pieces.SelectMany(p => b.Pieces.Select(q => (p, q))).OrderBy(x => Apart(x.p.Shape, x.q.Shape)))
        {
            if (best is not null && Apart(p.Shape, q.Shape) > best.Gap)
                break;
            var m = Meet(a, b, p, q);
            if (best is null || (m.Gap, -m.Area).CompareTo((best.Gap, -best.Area)) < 0)
                best = m;
        }
        return best!;
    }

    private static Meeting Meet(Part a, Part b, Piece p, Piece q)
    {
        // 重なっていれば、重なりを囲む面の真ん中。
        var inside = p.Surface.Where(s => q.Shape.Contains(s.At)).Concat(q.Surface.Where(s => p.Shape.Contains(s.At))).ToArray();
        if (inside.Length > 0)
            return new(a, b, p, q, 0, inside.Sum(s => s.Area), Snap(Middle(inside), p, q));
        // 離れていれば、最も近い所の真ん中。平らな面どうしでは、向かい合う範囲の真ん中になる。
        var (small, large) = p.Size <= q.Size ? (p, q) : (q, p);
        // 小さい物の近くだけを、細かく調べる。大きな床では、表面の点がまばらになるため。
        var from = small.Surface.Select(s => (s.At, s.Area, Near: Nearest(large, s.At))).ToArray();
        var gap = from.Min(s => (s.At - s.Near).Length);
        var close = from.Where(s => (s.At - s.Near).Length <= gap + 0.01 * small.Size).ToArray();
        var area = close.Sum(s => s.Area);
        return new(a, b, p, q, gap <= 1e-3 * small.Size ? 0 : gap, area, Snap(Middle(close.Select(s => ((s.At + s.Near) * 0.5, s.Area))), p, q));
    }

    /// <summary>物体の表面の、点 at に最も近い点。</summary>
    private static Vector3D Nearest(Piece piece, Vector3D at)
    {
        if (piece.Shape.Exact is { } exact)
        {
            var (distance, normal) = exact.Shape.Look(exact.Pose.Inverse().Transform(at));
            return at - exact.Pose.Rotation.Rotate(normal) * distance;
        }
        return piece.Surface.MinBy(s => (s.At - at).Length).At;
    }

    private static Vector3D Middle(IEnumerable<(Vector3D At, double Weight)> points)
    {
        var (sum, weight) = (Vector3D.Zero, 0.0);
        foreach (var (at, w) in points)
            (sum, weight) = (sum + at * w, weight + w);
        return sum * (1 / weight);
    }

    /// <summary>物体の中心を通る面に近ければ、ちょうどその面に置く。わずかなずれで、動きが傾かないようにする。</summary>
    private static Vector3D Snap(Vector3D point, Piece p, Piece q)
    {
        foreach (var piece in new[] { p, q }.OrderByDescending(x => x.Size))
        {
            var pose = new Pose(piece.Shape.Center, piece.Pose.Rotation);
            var local = pose.Inverse().Transform(point);
            var near = 0.06 * piece.Shape.HalfThickness;
            double Round(double x) => Math.Abs(x) < near ? 0 : x;
            point = pose.Transform(new(Round(local.X), Round(local.Y), Round(local.Z)));
        }
        return point;
    }

    /// <summary>動かない物、大きい物を、1つ目にする。どちらも同じなら、ツリーで先にある方。</summary>
    private static (Piece, Piece) Order(Meeting m, Scene scene)
    {
        var order = scene.InTreeOrder().Select((n, i) => (n.Id, i)).ToDictionary(x => x.Id, x => x.i);
        var second = m.A.Fixed != m.B.Fixed ? m.B.Fixed : order[m.Second.Node.Id] < order[m.First.Node.Id];
        return second ? (m.Second, m.First) : (m.First, m.Second);
    }

    /// <summary>関節の位置と Z 軸。</summary>
    private static (Vector3D Point, Vector3D Axis) Place(string kind, Meeting m, Piece first, Piece second)
    {
        var (from, to) = m.First == first ? (m.A, m.B) : (m.B, m.A);
        // 腕や脚の伸びる向き。動かない物は、大きさも置き方もさまざまなので、関節から相手への向きを使う。
        var along = to.Center - (from.Fixed ? m.Point : from.Center);
        if (along.Length < 1e-9 * second.Size)
            along = Vector3D.UnitZ;
        along = along.Normalized();
        // 細長い物(腕や脚)は、中心を結ぶ向きではなく、自分の長い向きに伸びる。角に付けた脚でも、関節の軸が傾かない。
        if (to.Pieces is [var only] && only.Long is { } length && Vector3D.Dot(length, along) is var share && Math.Abs(share) > 0.5)
            along = share > 0 ? length : -length;
        along = Tidy(along, first, second);
        if (kind != "hinge")
            return (m.Point, along);
        // 車輪のような平たい円は、面で触れていれば、自分の軸で回る。相手から半分はみ出していても、車輪の中心を通る軸にする。
        // 縁で触れている時は、車輪とは見ない。
        foreach (var piece in new[] { second, first })
            if (WheelRadius(piece) is { } radius)
            {
                var axle = piece.Pose.Rotation.Rotate(Vector3D.UnitZ);
                var middle = piece.Shape.Center + axle * Vector3D.Dot(m.Point - piece.Shape.Center, axle);
                if ((m.Point - middle).Length < 0.75 * radius)
                {
                    // 左右の車輪で軸の向きをそろえる。同じ速さのモーターで、同じ向きに進むように。
                    var way = Math.Abs(axle.X) > 0.7 ? axle.X : Math.Abs(axle.Y) > 0.5 ? axle.Y : axle.Z;
                    return (middle, way < 0 ? -axle : axle);
                }
            }
        // ひじやひざは、伸びる向きに垂直で、水平な軸で曲がる。
        var side = Math.Abs(along.Y) < 0.9 ? Vector3D.UnitY : Vector3D.UnitX;
        return (m.Point, (side - along * Vector3D.Dot(side, along)).Normalized());
    }

    /// <summary>車輪とみなせる平たい円の半径。ほかの形では null。</summary>
    private static double? WheelRadius(Piece piece)
    {
        if (piece.Node.Trait(TraitKeys.Shape) is not { } shape)
            return null;
        var wide = Math.Min(piece.Node.Scale.X, piece.Node.Scale.Y);
        return shape.Text("kind") switch
        {
            "torus" => (shape.Real("majorRadius") + shape.Real("minorRadius")) * wide,
            "cylinder" when shape.Real("height") * piece.Node.Scale.Z < shape.Real("radius") * wide => shape.Real("radius") * wide,
            _ => null,
        };
    }

    /// <summary>物体の軸とほぼ同じ向きなら、その軸にそろえる。</summary>
    private static Vector3D Tidy(Vector3D way, Piece first, Piece second)
    {
        foreach (var piece in new[] { second, first })
        foreach (var axis in new[] { Vector3D.UnitX, Vector3D.UnitY, Vector3D.UnitZ })
        {
            var turned = piece.Pose.Rotation.Rotate(axis);
            var share = Vector3D.Dot(turned, way);
            if (Math.Abs(share) > 0.9)
                return share > 0 ? turned : -turned;
        }
        return way;
    }

    /// <summary>Z 軸を axis に向ける、最も小さい回転。</summary>
    private static QuaternionD Facing(Vector3D axis) => Vector3D.Cross(Vector3D.UnitZ, axis) is { Length: > 1e-9 } turn
        ? QuaternionD.FromAxisAngle(turn, Math.Atan2(turn.Length, axis.Z)) : axis.Z > 0 ? QuaternionD.Identity : QuaternionD.FromAxisAngle(Vector3D.UnitX, Math.PI);

    /// <summary>両方を含む、最も内側のグループ。「一体」グループの中には入れない。</summary>
    private static Guid? Shared(Scene scene, Guid a, Guid b)
    {
        IEnumerable<Guid> Above(Guid id)
        {
            for (var p = scene.Nodes[id].Parent; p is { } current; p = scene.Nodes[current].Parent)
                yield return current;
        }
        var others = Above(b).ToHashSet();
        return Above(a).Where(others.Contains).Select(g => (Guid?)g).FirstOrDefault(g => scene.UnifiedRoot(g!.Value) is null);
    }

    private static SceneEditException Fail(string ja, string en) => new(new(null, null, new(ja, en)));
}
