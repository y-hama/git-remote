using System.Collections.Immutable;
using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>並べ方。</summary>
public enum ArrangeKind { AlignMin, AlignCenter, AlignMax, Distribute, Rest, Row, Grid, Circle }

/// <summary>
/// 配置の共通の仕組み。物の種類を問わず、囲む直方体だけを使って新しい位置を求め、位置の編集にする。
/// グループは中身をまとめた1つの塊として扱う。形の無い物（カメラ、照明）は、大きさの無い点とする。
/// </summary>
public static class Arrangement
{
    private readonly record struct Box(Vector3D Min, Vector3D Max)
    {
        public Vector3D Center => (Min + Max) * 0.5;
        public Vector3D Size => Max - Min;
        public Box Union(Box o) => new(new(Math.Min(Min.X, o.Min.X), Math.Min(Min.Y, o.Min.Y), Math.Min(Min.Z, o.Min.Z)), new(Math.Max(Max.X, o.Max.X), Math.Max(Max.Y, o.Max.Y), Math.Max(Max.Z, o.Max.Z)));
        public Box Moved(Vector3D by) => new(Min + by, Max + by);
    }

    /// <exception cref="SceneEditException">並べるのに足りる数の物が無い。</exception>
    public static IEnumerable<SceneEdit> Edits(Scene scene, IReadOnlyList<Guid> ids, ArrangeKind kind, int axis, Func<string, Mesh?> meshes)
    {
        // 選んだグループの中の物は、グループと一緒に動く。
        var chosen = ids.Where(scene.Nodes.ContainsKey).Distinct().ToHashSet();
        var tops = chosen.Where(id => !Ancestors(scene, id).Any(chosen.Contains)).ToList();
        var items = tops.Select(id => (Id: id, Box: BoundsOf(scene, id, meshes))).ToList();
        var needed = kind switch { ArrangeKind.Rest => 1, ArrangeKind.Distribute => 3, _ => 2 };
        if (items.Count < needed)
            throw new SceneEditException(new(null, null, new($"{needed} 個以上の物を選んでください", $"Select at least {needed} objects")));
        var moves = Moves(scene, items, kind, axis, meshes);
        return [.. moves.Where(m => m.Offset.Length > 1e-9).Select(m => Shift(scene, m.Id, m.Offset))];
    }

    /// <summary>
    /// 大きさを変えても、載っている面(床か、下の物の上の面)から浮いたり沈んだりしないようにする編集。
    /// 何にも載っていない物は、中心を動かさないので null。
    /// </summary>
    public static SceneEdit? KeepOnSupport(Scene before, Scene after, Guid id, Func<string, Mesh?> meshes)
    {
        const double touch = 1e-6;
        var old = BoundsOf(before, id, meshes);
        var own = before.Subtree(id).Select(n => n.Id).ToHashSet();
        var supported = Math.Abs(old.Min.Z) < touch || before.Nodes.Values.OfType<SceneObject>().Where(n => !own.Contains(n.Id) && n.Trait(TraitKeys.Gas) is null)
            .Select(n => ShapeBox(before, n, meshes)).OfType<Box>()
            .Any(s => Math.Abs(s.Max.Z - old.Min.Z) < touch && s.Min.X < old.Max.X && s.Max.X > old.Min.X && s.Min.Y < old.Max.Y && s.Max.Y > old.Min.Y);
        var rise = old.Min.Z - BoundsOf(after, id, meshes).Min.Z;
        return supported && Math.Abs(rise) > 1e-9 ? Shift(after, id, new(0, 0, rise)) : null;
    }

    /// <summary>一度に複製して作れる物の数の上限。</summary>
    public const int MostRepeats = 1000;

    /// <summary>
    /// 選択オブジェクト(全体を1つの塊とする)を、軸ごとの数と間隔の格子に複製する。間隔が 0 の軸は、塊の大きさを間隔にする。
    /// </summary>
    /// <exception cref="SceneEditException">選んでいないか、数が多すぎる。</exception>
    public static IEnumerable<SceneEdit> Repeat(Scene scene, IReadOnlyList<Guid> ids, int countX, int countY, int countZ, Vector3D pitch, Func<string, Mesh?> meshes)
    {
        var chosen = ids.Where(scene.Nodes.ContainsKey).Distinct().ToHashSet();
        var tops = chosen.Where(id => !Ancestors(scene, id).Any(chosen.Contains)).ToImmutableArray();
        if (tops.Length == 0)
            throw new SceneEditException(new(null, null, new("物を選んでください", "Select an object")));
        var (nx, ny, nz) = (Math.Max(countX, 1), Math.Max(countY, 1), Math.Max(countZ, 1));
        if ((double)nx * ny * nz * tops.Sum(id => scene.Subtree(id).Count()) > MostRepeats)
            throw new SceneEditException(new(null, null, new($"複製して作れる物は {MostRepeats} 個までです", $"At most {MostRepeats} objects can be made at once")));
        var size = tops.Select(id => BoundsOf(scene, id, meshes)).Aggregate((a, b) => a.Union(b)).Size;
        var step = new Vector3D(pitch.X != 0 ? pitch.X : size.X, pitch.Y != 0 ? pitch.Y : size.Y, pitch.Z != 0 ? pitch.Z : size.Z);
        var edits = new List<SceneEdit>();
        // 直前に作った物を写すと、一覧でも作った順に並ぶ。
        var last = tops;
        for (var k = 0; k < nz; k++)
            for (var j = 0; j < ny; j++)
                for (var i = 0; i < nx; i++)
                {
                    if (i == 0 && j == 0 && k == 0)
                        continue;
                    var copies = tops.Select(_ => Guid.NewGuid()).ToImmutableArray();
                    edits.Add(new SceneEdit.Duplicate(last, copies));
                    last = copies;
                    var offset = new Vector3D(i * step.X, j * step.Y, k * step.Z);
                    foreach (var (id, copy) in tops.Zip(copies))
                    {
                        var world = scene.WorldPose(id);
                        var moved = world with { Position = world.Position + offset };
                        edits.Add(new SceneEdit.SetPose(copy, scene.Nodes[id].Parent is { } parent ? scene.WorldPose(parent).Inverse() * moved : moved));
                    }
                }
        return edits;
    }

    private static IEnumerable<(Guid Id, Vector3D Offset)> Moves(Scene scene, List<(Guid Id, Box Box)> items, ArrangeKind kind, int axis, Func<string, Mesh?> meshes)
    {
        var all = items.Select(i => i.Box).Aggregate((a, b) => a.Union(b));
        switch (kind)
        {
            case ArrangeKind.AlignMin:
                return items.Select(i => (i.Id, Along(axis, At(all.Min, axis) - At(i.Box.Min, axis))));
            case ArrangeKind.AlignMax:
                return items.Select(i => (i.Id, Along(axis, At(all.Max, axis) - At(i.Box.Max, axis))));
            case ArrangeKind.AlignCenter:
                return items.Select(i => (i.Id, Along(axis, At(all.Center, axis) - At(i.Box.Center, axis))));
            case ArrangeKind.Distribute:
            {
                // 両端は動かさず、間のすき間を同じにする。
                var order = items.OrderBy(i => At(i.Box.Center, axis)).ToList();
                var (first, last) = (order[0].Box, order[^1].Box);
                var gap = (At(last.Min, axis) - At(first.Max, axis) - order.Skip(1).SkipLast(1).Sum(i => At(i.Box.Size, axis))) / (order.Count - 1);
                var at = At(first.Max, axis) + gap;
                return [.. order.Skip(1).SkipLast(1).Select(i =>
                {
                    var move = (i.Id, Along(axis, at - At(i.Box.Min, axis)));
                    at += At(i.Box.Size, axis) + gap;
                    return move;
                })];
            }
            case ArrangeKind.Rest:
                return Rest(scene, items, meshes);
            case ArrangeKind.Row:
            {
                // 今の順のまま、同じすき間で1列に詰め直す。すき間は、平均の大きさの4分の1。
                var order = items.OrderBy(i => At(i.Box.Center, axis)).ToList();
                var gap = order.Average(i => At(i.Box.Size, axis)) / 4;
                var at = At(all.Center, axis) - (order.Sum(i => At(i.Box.Size, axis)) + gap * (order.Count - 1)) / 2;
                return [.. order.Select(i =>
                {
                    var move = (i.Id, Along(axis, at - At(i.Box.Min, axis)));
                    at += At(i.Box.Size, axis) + gap;
                    return move;
                })];
            }
            case ArrangeKind.Grid:
            {
                // 選んだ順に、手前の左から並べる。高さは変えない。
                var columns = (int)Math.Ceiling(Math.Sqrt(items.Count));
                var rows = (items.Count + columns - 1) / columns;
                var (dx, dy) = (items.Max(i => i.Box.Size.X) * 1.25, items.Max(i => i.Box.Size.Y) * 1.25);
                return items.Select((i, n) => (i.Id, new Vector3D(
                    all.Center.X + (n % columns - (columns - 1) / 2.0) * dx - i.Box.Center.X,
                    all.Center.Y + (n / columns - (rows - 1) / 2.0) * dy - i.Box.Center.Y, 0)));
            }
            case ArrangeKind.Circle:
            {
                var width = items.Max(i => Math.Max(i.Box.Size.X, i.Box.Size.Y)) * 1.25;
                var radius = width / (2 * Math.Sin(Math.PI / items.Count));
                return items.Select((i, n) =>
                {
                    var angle = 2 * Math.PI * n / items.Count;
                    return (i.Id, new Vector3D(all.Center.X + radius * Math.Cos(angle) - i.Box.Center.X, all.Center.Y + radius * Math.Sin(angle) - i.Box.Center.Y, 0));
                });
            }
            default:
                throw new ArgumentOutOfRangeException(nameof(kind));
        }
    }

    /// <summary>低い物から順に、真下にある物（無ければ高さ 0 の面）へ下ろすか、載せる。下ろした物は、次の物の台になる。</summary>
    private static List<(Guid, Vector3D)> Rest(Scene scene, List<(Guid Id, Box Box)> items, Func<string, Mesh?> meshes)
    {
        var moving = items.SelectMany(i => scene.Subtree(i.Id)).Select(n => n.Id).ToHashSet();
        var supports = scene.Nodes.Values.OfType<SceneObject>().Where(n => !moving.Contains(n.Id) && n.Trait(TraitKeys.Gas) is null)
            .Select(n => ShapeBox(scene, n, meshes)).OfType<Box>().ToList();
        var moves = new List<(Guid, Vector3D)>();
        foreach (var (id, box) in items.OrderBy(i => i.Box.Min.Z))
        {
            // 台にするのは、上から見て重なり、中心が自分より下にある物。
            var under = supports.Where(s => s.Center.Z < box.Center.Z && s.Min.X < box.Max.X && s.Max.X > box.Min.X && s.Min.Y < box.Max.Y && s.Max.Y > box.Min.Y).ToList();
            var move = new Vector3D(0, 0, (under.Count > 0 ? under.Max(s => s.Max.Z) : 0) - box.Min.Z);
            moves.Add((id, move));
            supports.Add(box.Moved(move));
        }
        return moves;
    }

    private static double At(Vector3D v, int axis) => axis switch { 0 => v.X, 1 => v.Y, _ => v.Z };

    private static Vector3D Along(int axis, double value) => axis switch { 0 => new(value, 0, 0), 1 => new(0, value, 0), _ => new(0, 0, value) };

    private static IEnumerable<Guid> Ancestors(Scene scene, Guid id)
    {
        for (var parent = scene.Nodes[id].Parent; parent is { } p; parent = scene.Nodes[p].Parent)
            yield return p;
    }

    private static Box? ShapeBox(Scene scene, SceneObject node, Func<string, Mesh?> meshes) =>
        GroupShape.HasShape(node) && BodyShape.Of(node, scene.WorldPose(node.Id), meshes) is { } shape ? new(shape.Min, shape.Max) : null;

    private static Box BoundsOf(Scene scene, Guid id, Func<string, Mesh?> meshes)
    {
        var boxes = scene.Subtree(id).OfType<SceneObject>().Select(n => ShapeBox(scene, n, meshes)).OfType<Box>().ToList();
        if (boxes.Count > 0)
            return boxes.Aggregate((a, b) => a.Union(b));
        var at = scene.WorldPose(id).Position;
        return new(at, at);
    }

    private static SceneEdit Shift(Scene scene, Guid id, Vector3D offset)
    {
        var node = scene.Nodes[id];
        var world = scene.WorldPose(id);
        var moved = world with { Position = world.Position + offset };
        return new SceneEdit.SetPose(id, node.Parent is { } parent ? scene.WorldPose(parent).Inverse() * moved : moved);
    }
}
