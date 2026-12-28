using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>近い所にある1点。</summary>
/// <param name="Gap">すき間。重なっていれば負。</param>
/// <param name="Weight">衝突で押し合うばねの強さの比。</param>
internal readonly record struct Touch(Vector3D Point, Vector3D Normal, double Gap, double Weight);

/// <summary>2つの物体の間の、触れている（または近い）点の集まり。法線は1つ目の物体から2つ目へ向く。</summary>
internal sealed record Manifold(int First, int Second, List<Touch> Points, bool Flat)
{
    public double Gap => Points.Min(p => p.Gap);
}

/// <summary>今の位置に置いた形。</summary>
internal sealed class PlacedShape
{
    private readonly Pose local, world;
    private readonly Pose toLocal;

    public RigidGeometry Geometry { get; }
    public SolidShape? Shape { get; }
    public Vector3D Center { get; }

    public PlacedShape(RigidGeometry geometry, Pose placement)
    {
        (Geometry, Placement) = (geometry, placement);
        Back = placement.Inverse();
        Center = placement.Transform(geometry.Center);
        (Shape, local) = geometry.Exact is { } e ? (e.Shape, e.Pose) : (null, new(Vector3D.Zero, QuaternionD.Identity));
        world = placement * local;
        toLocal = world.Inverse();
    }

    public Pose Placement { get; }
    public Pose Back { get; }

    public (double Distance, Vector3D Normal) Look(Vector3D p)
    {
        if (Shape is null)
        {
            var (far, normal) = Geometry.Look(Back.Transform(p));
            return (far, Placement.Rotation.Rotate(normal));
        }
        var (d, n) = Shape.Look(toLocal.Transform(p));
        return (d, world.Rotation.Rotate(n));
    }

    public double Distance(Vector3D p) => Shape is null ? Geometry.Look(Back.Transform(p)).Distance : Shape.Look(toLocal.Transform(p)).Distance;
    public Vector3D Turn(Vector3D local) => world.Rotation.Rotate(local);
    public Vector3D At(Rim rim, double t) => world.Transform(rim.At(t));
    /// <summary>向き n について、物体の中での n·p の最大値。</summary>
    public double Reach(Vector3D n) => Vector3D.Dot(n, world.Position) + Shape!.Reach(toLocal.Rotation.Rotate(n));
}

/// <summary>2つの剛体が触れる点を求める。</summary>
internal static class RigidContacts
{
    /// <summary>円を調べる時の点の数。</summary>
    private const int around = 24;

    /// <param name="margin">すき間がこれより小さい点を返す。</param>
    public static Manifold? Find(int first, PlacedShape a, int second, PlacedShape b, double margin)
    {
        var points = a.Shape is { Convex: true } && b.Shape is { Convex: true } ? Convex(a, b, margin) : a.Shape is not null && b.Shape is not null ? Swept(a, b, margin) : Sampled(a, b, margin);
        return points.Count == 0 ? null : new(first, second, points, a.Shape is { Convex: true } && b.Shape is { Convex: true });
    }

    private static Touch Turned(Touch t) => t with { Normal = -t.Normal };

    /// <summary>1つの谷を持つ関数の、最小の位置。</summary>
    private static double Lowest(Func<double, double> f, double low, double high, int count = 22)
    {
        const double ratio = 0.6180339887498949;
        var (x, y) = (high - ratio * (high - low), low + ratio * (high - low));
        var (fx, fy) = (f(x), f(y));
        for (var i = 0; i < count; i++)
            if (fx <= fy)
            {
                (high, y, fy) = (y, x, fx);
                x = high - ratio * (high - low);
                fx = f(x);
            }
            else
            {
                (low, x, fx) = (x, y, fy);
                y = low + ratio * (high - low);
                fy = f(y);
            }
        var middle = (low + high) / 2;
        // 端が最も低い時は、ちょうど端を返す。
        var best = f(middle);
        foreach (var end in new[] { low, high })
            if (f(end) <= best)
                (middle, best) = (end, f(end));
        return middle;
    }

    /// <summary>ok な点 inside と、そうでない点 outside の境目。</summary>
    private static double Border(Func<double, bool> ok, double inside, double outside)
    {
        for (var i = 0; i < 18; i++)
        {
            var middle = (inside + outside) / 2;
            if (ok(middle)) inside = middle;
            else outside = middle;
        }
        return inside;
    }

    /// <summary>
    /// 凸な形どうし。2つを分ける平面は1つなので、まずその向きを決め、次に平面に沿って重なる範囲の角を求める。
    /// </summary>
    private static List<Touch> Convex(PlacedShape a, PlacedShape b, double margin)
    {
        var scale = Math.Min(a.Geometry.Scale, b.Geometry.Scale);
        // 球が触れるのは、常に1点である。
        if (a.Shape!.Rims is [{ Kind: RimKind.Point }] || b.Shape!.Rims is [{ Kind: RimKind.Point }])
            return Swept(a, b, margin);

        var (direction, gap) = (Vector3D.Zero, double.NegativeInfinity);
        void Try(Vector3D n)
        {
            if (n.Length < 1e-9)
                return;
            n = n.Normalized();
            var g = -b.Reach(-n) - a.Reach(n);
            if (g > gap)
                (direction, gap) = (n, g);
        }
        // 平らな面で触れているなら、その面の法線が答えである。物体の点がその平面まで届いているかで確かめられる。
        foreach (var n in a.Shape.Faces)
            Try(a.Turn(n));
        foreach (var n in b.Shape.Faces)
            Try(-b.Turn(n));
        if (gap > margin)
            return [];
        if (direction != Vector3D.Zero && Facing(a, b, direction, margin, scale) is { Count: > 0 } facing && facing.Min(p => p.Gap) <= gap + 1e-6 * scale)
            return Outline(facing, direction, 1e-3 * scale);

        var near = new List<(Vector3D Point, Vector3D Along)>[] { [], [] };
        for (var side = 0; side < 2; side++)
        {
            var (own, other, sign) = side == 0 ? (a, b, -1) : (b, a, 1);
            foreach (var rim in own.Shape!.Rims)
            {
                double Off(double t) => other.Distance(own.At(rim, t)) - rim.Radius(t);
                var middle = own.At(rim, 0.5);
                var length = rim.Kind switch { RimKind.Point => 0, RimKind.Line => (own.At(rim, 0) - middle).Length, _ => 2 * (own.At(rim, 0) - (own.At(rim, 0) + middle) * 0.5).Length };
                if (other.Distance(middle) - length > margin + Math.Max(rim.Radius(0), rim.Radius(1)))
                    continue;
                var at = rim.Kind switch
                {
                    RimKind.Point => 0,
                    RimKind.Line => Lowest(Off, 0, 1),
                    _ => Enumerable.Range(0, around).MinBy(i => Off((double)i / around)) is var i ? Lowest(Off, (i - 1.0) / around, (i + 1.0) / around) : 0,
                };
                var p = own.At(rim, at);
                var (d, n) = other.Look(p);
                if (d - rim.Radius(at) > margin)
                    continue;
                Try(n * sign);
                if (rim.Kind != RimKind.Point)
                    near[side].Add((p, (own.At(rim, at + 1e-4) - own.At(rim, at - 1e-4)).Normalized()));
            }
        }
        // 稜線どうしが交わる時の向き。
        foreach (var (p, u) in near[0])
        foreach (var (q, v) in near[1])
        {
            if ((p - q).Length > 2 * margin + 0.05 * scale)
                continue;
            var cross = Vector3D.Cross(u, v);
            Try(cross);
            Try(-cross);
        }
        if (direction == Vector3D.Zero || gap > margin)
            return [];
        return Outline(Facing(a, b, direction, margin, scale), direction, 1e-3 * scale);
    }

    /// <summary>法線が direction の平面に沿って、2つの凸な形が向かい合う範囲の角。</summary>
    private static List<Touch> Facing(PlacedShape a, PlacedShape b, Vector3D direction, double margin, double scale)
    {
        var found = new List<Touch>();
        var tolerance = 2e-4 * scale;
        for (var side = 0; side < 2; side++)
        {
            var (own, other) = side == 0 ? (a, b) : (b, a);
            var n = side == 0 ? direction : -direction;
            // n は own から other へ向く。other の手前の平面までの距離がすき間になる。
            var plane = -other.Reach(-n);
            foreach (var rim in own.Shape!.Rims)
            {
                Vector3D At(double t) => own.At(rim, t) + n * rim.Radius(t);
                double Gap(double t) => plane - Vector3D.Dot(n, At(t));
                // 平面までの距離と物体までの距離が同じなら、点は面の真上にある。
                double Aside(double t) => At(t) is var p ? other.Distance(p) - (plane - Vector3D.Dot(n, p)) : 0;
                bool Over(double t) => Aside(t) <= tolerance;
                void Add(double t)
                {
                    var g = Gap(t);
                    var p = At(t);
                    if (g <= margin && !found.Any(f => Math.Abs(f.Gap - g) < 1e-3 * scale && (f.Point - p).Length < 1e-3 * scale))
                        found.Add(new(p, direction, g, 0));
                }
                if (rim.Kind == RimKind.Point)
                {
                    if (Over(0))
                        Add(0);
                }
                else if (rim.Kind == RimKind.Line && rim.Radius(0) > 0)
                {
                    // 側面どうしが交わる点。軸に垂直な向きでなければ、点は物体の外に出る。
                    var t = Lowest(s => other.Distance(own.At(rim, s)) - rim.Radius(s), 0, 1);
                    if (Over(t) && own.Distance(At(t)) <= tolerance)
                        Add(t);
                }
                else if (rim.Kind == RimKind.Line)
                {
                    if (Math.Min(Gap(0), Gap(1)) > margin)
                        continue;
                    var (from, to) = (Over(0), Over(1));
                    if (from) Add(0);
                    if (to) Add(1);
                    if (from && to)
                        continue;
                    var t = from ? 0 : to ? 1 : Lowest(Aside, 0, 1);
                    if (!Over(t))
                        continue;
                    if (!from) Add(Border(Over, t, 0));
                    if (!to) Add(Border(Over, t, 1));
                }
                else
                {
                    var gaps = Enumerable.Range(0, around).Select(i => Gap((double)i / around)).ToArray();
                    var best = Array.IndexOf(gaps, gaps.Min());
                    var lowest = Lowest(Gap, (best - 1.0) / around, (best + 1.0) / around);
                    if (Over(lowest))
                        Add(lowest);
                    var over = new bool[around];
                    // 円が平面にほぼ平行な時だけ、円の全体で支える。転がる時に、これから触れる点を先に支えないためである。
                    var level = gaps.Max() - gaps.Min() <= 0.04 * own.Shape.Radius;
                    for (var i = 0; i < around; i++)
                        if ((over[i] = Over((double)i / around)) && level)
                            Add((double)i / around);
                    for (var i = 0; i < around; i++)
                        if (over[i] != over[(i + 1) % around])
                            Add(over[i] ? Border(Over, (double)i / around, (i + 1.0) / around) : Border(Over, (i + 1.0) / around, (double)i / around));
                }
            }
        }
        return found;
    }

    /// <summary>平らに触れている点は、外側の角だけを残す。剛体では、面に広がる圧力は角の点の力と同じ働きをする。</summary>
    private static List<Touch> Outline(List<Touch> points, Vector3D normal, double flat)
    {
        if (points.Count < 3)
            return points;
        var level = points.Min(p => p.Gap) + flat;
        var outline = Hull([.. points.Where(p => p.Gap <= level)], normal);
        return [.. outline, .. points.Where(p => p.Gap > level)];
    }

    private static (Vector3D U, Vector3D V) Plane(Vector3D n)
    {
        var u = Vector3D.Cross(n, Math.Abs(n.X) < 0.7 ? Vector3D.UnitX : Vector3D.UnitY).Normalized();
        return (u, Vector3D.Cross(n, u));
    }

    /// <summary>平面に写した点を囲む凸多角形。</summary>
    private static List<Touch> Hull(List<Touch> points, Vector3D normal)
    {
        if (points.Count < 3)
            return points;
        var (u, v) = Plane(normal);
        var flat = points.Select(p => (X: Vector3D.Dot(p.Point, u), Y: Vector3D.Dot(p.Point, v), Touch: p)).OrderBy(p => p.X).ThenBy(p => p.Y).ToList();
        var size = flat.Max(p => Math.Max(Math.Abs(p.X - flat[0].X), Math.Abs(p.Y - flat[0].Y)));
        var hull = new List<(double X, double Y, Touch Touch)>();
        foreach (var pass in new[] { flat, Enumerable.Reverse(flat) })
        {
            var start = hull.Count;
            foreach (var p in pass)
            {
                while (hull.Count >= start + 2 && (hull[^1].X - hull[^2].X) * (p.Y - hull[^2].Y) - (hull[^1].Y - hull[^2].Y) * (p.X - hull[^2].X) <= 1e-6 * size * size)
                    hull.RemoveAt(hull.Count - 1);
                hull.Add(p);
            }
            hull.RemoveAt(hull.Count - 1);
        }
        return [.. hull.Select(p => p.Touch)];
    }

    /// <summary>輪郭の線に沿って動く球が、相手に最も近づく点。へこんだ形（トーラス）と球に使う。</summary>
    private static List<Touch> Swept(PlacedShape a, PlacedShape b, double margin)
    {
        var found = new List<Touch>();
        var scale = Math.Min(a.Geometry.Scale, b.Geometry.Scale);
        var single = a.Shape!.Rims is [{ Kind: RimKind.Point }] || b.Shape!.Rims is [{ Kind: RimKind.Point }];
        for (var side = 0; side < 2; side++)
        {
            var (own, other) = side == 0 ? (a, b) : (b, a);
            // 相手が球なら、球の側から調べるだけで足りる。
            if (single && own.Shape!.Rims is not [{ Kind: RimKind.Point }])
                continue;
            foreach (var rim in own.Shape!.Rims)
            {
                double Off(double t) => other.Distance(own.At(rim, t)) - rim.Radius(t);
                void Add(double t)
                {
                    var p = own.At(rim, t);
                    var (d, n) = other.Look(p);
                    var gap = d - rim.Radius(t);
                    p -= n * rim.Radius(t);
                    // 円柱の側面は軸の線で表すため、軸に垂直でない向きには、点が物体の外に出る。その向きで触れるのは縁の円である。
                    if (rim.Kind == RimKind.Line && rim.Radius(t) > 0 && own.Distance(p) > 2e-4 * scale)
                        return;
                    if (gap <= margin && !found.Any(f => (f.Point - p).Length < 1e-3 * scale))
                        found.Add(new(p, side == 0 ? -n : n, gap, 1));
                }
                if (rim.Kind == RimKind.Point)
                {
                    Add(0);
                    continue;
                }
                var values = Enumerable.Range(0, around + 1).Select(i => Off((double)i / around)).ToArray();
                for (var i = 0; i <= around; i++)
                {
                    if (values[i] > margin || rim.Kind == RimKind.Circle && i == around)
                        continue;
                    Add((double)i / around);
                    var (before, after) = (i > 0 ? values[i - 1] : rim.Kind == RimKind.Circle ? values[around - 1] : double.PositiveInfinity, i < around ? values[i + 1] : double.PositiveInfinity);
                    if (values[i] < before && values[i] <= after)
                        Add(Lowest(Off, rim.Kind == RimKind.Circle ? (i - 1.0) / around : Math.Max(0, i - 1.0) / around, rim.Kind == RimKind.Circle ? (i + 1.0) / around : Math.Min(around, i + 1.0) / around));
                }
            }
            if (single)
                break;
        }
        return found;
    }

    /// <summary>格子で表した形。表面の点を1つずつ調べる。</summary>
    private static List<Touch> Sampled(PlacedShape a, PlacedShape b, double margin)
    {
        var found = new List<Facet>();
        Search(a, b, margin, found, false);
        Search(b, a, margin, found, true);
        return Flatten(found, Math.Min(a.Geometry.Scale, b.Geometry.Scale));
    }

    /// <summary>接触の点と、その点で向かい合う2つの面（面の上の点と外向きの法線）。</summary>
    private readonly record struct Facet(Touch Touch, Vector3D OnA, Vector3D NormalA, Vector3D OnB, Vector3D NormalB);

    /// <summary>
    /// 平らな面どうしが向かい合う点の集まりは、輪郭の点だけにする。面の上ではすき間が場所の1次式なので、最も近い点は輪郭にあり、
    /// 剛体では、面に広がる圧力は輪郭の点の力と同じ働きをする。面積（衝突の硬さに使う）は、残した点に分ける。
    /// </summary>
    private static List<Touch> Flatten(List<Facet> found, double scale)
    {
        const double parallel = 1 - 1e-8;
        var flat = 1e-5 * scale;
        var faces = new List<(Facet First, List<Touch> Points)>();
        foreach (var f in found)
        {
            var face = faces.FindIndex(g => Vector3D.Dot(g.First.NormalA, f.NormalA) > parallel && Vector3D.Dot(g.First.NormalB, f.NormalB) > parallel
                && Math.Abs(Vector3D.Dot(f.OnA - g.First.OnA, f.NormalA)) <= flat && Math.Abs(Vector3D.Dot(f.OnB - g.First.OnB, f.NormalB)) <= flat);
            if (face < 0)
                faces.Add((f, [f.Touch]));
            else
                faces[face].Points.Add(f.Touch);
        }
        var result = new List<Touch>();
        foreach (var (first, points) in faces)
        {
            if (points.Count <= 4)
            {
                result.AddRange(points);
                continue;
            }
            var hull = Hull(points, first.Touch.Normal);
            var share = points.Sum(p => p.Weight) / hull.Count;
            result.AddRange(hull.Select(p => p with { Weight = share }));
        }
        return result;
    }

    private static void Search(PlacedShape a, PlacedShape b, double margin, List<Facet> found, bool swapped)
    {
        var reach = b.Geometry.Radius + margin;
        foreach (var s in a.Geometry.Surface)
        {
            var x = a.Placement.Transform(s.Position);
            if ((x - b.Center).Length > reach)
                continue;
            var (gap, nb) = b.Look(x);
            if (gap > margin + 0.25 * a.Geometry.Scale || nb == Vector3D.Zero)
                continue;
            var na = a.Placement.Rotation.Rotate(s.Normal);
            if (Vector3D.Dot(na, nb) >= 0)
                continue;
            (x, na, nb, gap) = Slide(a, b, x, na, nb, gap);
            if (gap > margin)
                continue;
            var touch = new Touch(x, (na - nb).Normalized(), gap, s.Area);
            // x は a の面の上の点。向かいの面の点は、法線に沿ってすき間だけ先にある。
            var across = x - nb * gap;
            found.Add(swapped ? new(Turned(touch), across, nb, x, na) : new(touch, x, na, across, nb));
        }
    }

    /// <summary>
    /// 物体 a の表面に沿って、b とのすき間が最も小さい点へ移る。曲面どうしは2つの法線が向き合う所で触れるため、
    /// 表面の点の間隔より細かく位置を決めないと、力の向きがずれる。平らな面では動かない。
    /// </summary>
    private static (Vector3D Point, Vector3D Na, Vector3D Nb, double Gap) Slide(PlacedShape a, PlacedShape b, Vector3D x, Vector3D na, Vector3D nb, double gap)
    {
        (Vector3D Point, Vector3D Na, Vector3D Nb, double Gap)? At(Vector3D p)
        {
            var (off, n) = a.Look(p);
            if (n == Vector3D.Zero)
                return null;
            p -= n * off;
            // 三角形の面を持つ形では、角の近くで1回では表面に戻らないことがある。表面の外の点を接触にしない。
            if (a.Geometry.Faceted)
                for (var i = 0; ; i++)
                {
                    (off, var next) = a.Look(p);
                    if (Math.Abs(off) <= 1e-4 * a.Geometry.Scale)
                        break;
                    if (i == 4 || next == Vector3D.Zero)
                        return null;
                    (n, p) = (next, p - next * off);
                }
            var (g, other) = b.Look(p);
            return other == Vector3D.Zero ? null : (p, n, other, g);
        }
        Vector3D Slope((Vector3D Point, Vector3D Na, Vector3D Nb, double Gap) c) => c.Nb - c.Na * Vector3D.Dot(c.Na, c.Nb);

        var h = a.Geometry.Scale;
        var here = (Point: x, Na: na, Nb: nb, Gap: gap);
        for (var i = 0; i < 4; i++)
        {
            var slope = Slope(here);
            if (slope.Length < 1e-6)
                break;
            // 少し動かした時の傾きの変わり方から、最小の位置を見積もる。
            var way = slope * (-1 / slope.Length);
            var trial = 0.1 * h;
            if (At(here.Point + way * trial) is not { } probe)
                break;
            var curvature = (slope.Length + Vector3D.Dot(Slope(probe), way)) / trial;
            var distance = curvature > slope.Length / h ? slope.Length / curvature : h;
            if (At(here.Point + way * distance) is not { } next || next.Gap >= here.Gap || (next.Point - x).Length > 1.5 * h)
                break;
            here = next;
        }
        return here;
    }

    /// <summary>衝突で押し合うばね。Weight は、触れた面の形から決まるばねの強さ（ヤング率を除く）。</summary>
    public static IEnumerable<Touch> Springs(Manifold m, double scale, double touch)
    {
        var points = m.Points.Where(p => p.Gap <= touch).ToList();
        if (!m.Flat)
            return points.Select(p => p with { Weight = p.Weight * 0.1 * scale / points.Sum(q => q.Weight) });
        var normal = points[0].Normal;
        points = Hull(points, normal);
        if (points.Count == 1)
            return [points[0] with { Weight = 0.1 * scale }];
        if (points.Count == 2)
        {
            // 線で触れる時（円柱の側面など）。両端と中央に、線に広がる力と同じ働きになる重みを付ける。
            var (p, q) = (points[0], points[1]);
            var line = Math.PI / 4 * (p.Point - q.Point).Length;
            return [p with { Weight = line / 6 }, q with { Weight = line / 6 }, p with { Point = (p.Point + q.Point) * 0.5, Weight = line * 2 / 3 }];
        }
        // 面で触れる時。三角形に分け、辺の中点に面積の 1/3 ずつを持たせると、面に広がる力と合力もモーメントも同じになる。
        var springs = new List<Touch>();
        for (var i = 1; i + 1 < points.Count; i++)
        {
            var (p, q, r) = (points[0].Point, points[i].Point, points[i + 1].Point);
            var area = Vector3D.Cross(q - p, r - p).Length / 2;
            foreach (var middle in new[] { (p + q) * 0.5, (q + r) * 0.5, (r + p) * 0.5 })
                springs.Add(points[0] with { Point = middle, Weight = area / 3 });
        }
        var total = springs.Sum(s => s.Weight);
        // 平らな面を押し込む時の硬さ 2aE*（a は同じ面積の円の半径）に合わせる。
        return springs.Select(s => s with { Weight = s.Weight / total * 2 * Math.Sqrt(total / Math.PI) });
    }
}
