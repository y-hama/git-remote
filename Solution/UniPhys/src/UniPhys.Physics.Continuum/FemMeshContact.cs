using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>網目の表面。節点と面の三角形（外向き）。</summary>
public sealed class FemSkin
{
    private static readonly int[][] Sides = [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];

    public FemSkin(int[] cells)
    {
        var faces = new Dictionary<(int, int, int, int), (int Count, int[] Nodes)>();
        for (var e = 0; e < cells.Length / 8; e++)
            foreach (var side in Sides)
            {
                int[] nodes = [.. side.Select(a => cells[8 * e + a])];
                var sorted = nodes.Order().ToArray();
                var key = (sorted[0], sorted[1], sorted[2], sorted[3]);
                faces[key] = (faces.GetValueOrDefault(key).Count + 1, nodes);
            }
        Triangles = [.. faces.Values.Where(f => f.Count == 1).SelectMany(f => new (int, int, int)[] { (f.Nodes[0], f.Nodes[1], f.Nodes[2]), (f.Nodes[0], f.Nodes[2], f.Nodes[3]) })];
        Nodes = [.. Triangles.SelectMany(t => new[] { t.A, t.B, t.C }).Distinct().Order()];
    }

    public (int A, int B, int C)[] Triangles { get; }
    public int[] Nodes { get; }
}

/// <summary>接触する物1つの、節点の今の状態。Velocities は接触で書き換える。</summary>
public sealed class FemTouching(FemSkin skin, Vector3D[] positions, Vector3D[] velocities, double[] masses, ContactRule rule, double shear, double thickness)
{
    public FemSkin Skin { get; } = skin;
    public Vector3D[] Positions { get; } = positions;
    public Vector3D[] Velocities { get; } = velocities;
    public double[] Masses { get; } = masses;
    public ContactRule Rule { get; } = rule;
    /// <summary>横弾性率 [Pa]。</summary>
    public double Shear { get; } = shear;
    /// <summary>食い込みとみなす深さの上限 [m]。要素の幅ほど。</summary>
    public double Thickness { get; } = thickness;
    public bool Changed { get; set; }
}

/// <summary>
/// 網目の表面どうしの接触。一方の表面の節点が他方の表面より内側に入ると、深さに比例する力で押し返す（ばねの接触）。
/// ばねに蓄えた分は離れる時に戻るので、ぶつかって跳ね返る時にエネルギーが失われない。力は作用と反作用が同じ大きさなので、運動量は保たれる。摩擦はクーロンの法則。
/// </summary>
public static class FemMeshContact
{
    /// <summary>ばねの固さを、横弾性率 × 要素の幅の何倍にするか。刻みは横波が要素を渡る時間の 0.4 倍なので、固さ × 刻み² ÷ 節点の質量は 0.3 ほどになり、発散しない。</summary>
    private const double Stiffness = 1;

    private sealed class Point
    {
        public required FemTouching From, To;
        public int Node;
        public (int A, int B, int C) Face;
        public (double A, double B, double C) Weight;
        public Vector3D Normal;
        /// <summary>節点が受け持つ表面の面積 ÷ 要素の幅の2乗。</summary>
        public double Depth, Inverse, Share;
    }

    /// <summary>a と b の間の力積を速度に加える。戻り値は摩擦で熱になったエネルギー [J]。</summary>
    public static double Solve(FemTouching a, FemTouching b, double dt, ref double stored)
    {
        var points = new List<Point>();
        Find(a, b, points);
        Find(b, a, points);
        // 離れている組は、預かっている分を持ち越さない。
        if (points.Count == 0)
        {
            stored = 0;
            return 0;
        }
        var heat = 0.0;
        var sliding = a.Rule.FrictionWith(b.Rule);
        // 面と節点の両方向から調べるので、同じ所を2回押す。固さは半分ずつにする。
        // ばねの固さは、刻みや当たる場所で変えない。変えると、蓄えた分より多く返ってエネルギーが増える。刻みが長すぎる時だけ、発散しない固さに抑える。
        var spring = Stiffness * Math.Min(a.Shear * a.Thickness, b.Shear * b.Thickness);
        var pushes = points.Select(p => 0.5 * Math.Min(spring * dt, 1 / (p.Inverse * dt)) * p.Depth * p.Share).ToArray();
        Push(a, b, points, pushes, ref stored);
        for (var i = 0; i < points.Count; i++)
        {
            var p = points[i];
            var relative = Relative(p);
            var slide = relative - p.Normal * Vector3D.Dot(relative, p.Normal);
            var speed = slide.Length;
            if (!(speed > 0) || !(sliding > 0))
                continue;
            // 滑りを止める力積と、摩擦の上限の小さい方。
            var size = Math.Min(speed / p.Inverse, sliding * pushes[i]);
            var drag = slide * (-size / speed);
            Apply(p, drag);
            var after = Relative(p);
            heat -= Vector3D.Dot(drag, (slide + (after - p.Normal * Vector3D.Dot(after, p.Normal))) * 0.5);
        }
        return Math.Max(0, heat);
    }

    /// <summary>
    /// 押し返す力積を加える。接触は、受け取った分より多くのエネルギーを返さない。stored は、この組の接触が受け取って、まだ返していないエネルギー [J]。
    /// 面の切り替わりや刻みの変化でばねが多く返そうとする時は、力積を同じ割合で小さくする。割合は全部の力積で同じなので、運動量は保たれる。
    /// </summary>
    private static void Push(FemTouching a, FemTouching b, List<Point> points, double[] pushes, ref double stored)
    {
        Vector3D[] first = [.. a.Velocities], second = [.. b.Velocities];
        for (var i = 0; i < points.Count; i++)
            Apply(points[i], points[i].Normal * pushes[i]);
        // 力積を s 倍した時のエネルギーの増分は、linear s + square s²。
        var (linear, square) = (0.0, 0.0);
        foreach (var (t, before) in new[] { (a, first), (b, second) })
            for (var n = 0; n < before.Length; n++)
            {
                var change = t.Velocities[n] - before[n];
                linear += t.Masses[n] * Vector3D.Dot(before[n], change);
                square += t.Masses[n] * Vector3D.Dot(change, change) / 2;
            }
        var share = 1.0;
        if (linear + square > stored && square > 0)
        {
            share = Math.Clamp((-linear + Math.Sqrt(Math.Max(0, linear * linear + 4 * square * stored))) / (2 * square), 0, 1);
            foreach (var (t, before) in new[] { (a, first), (b, second) })
                for (var n = 0; n < before.Length; n++)
                    t.Velocities[n] = before[n] + (t.Velocities[n] - before[n]) * share;
            for (var i = 0; i < pushes.Length; i++)
                pushes[i] *= share;
        }
        stored = Math.Max(0, stored - linear * share - square * share * share);
    }

    private static Vector3D Relative(Point p)
    {
        var v = p.To.Velocities;
        return p.From.Velocities[p.Node] - v[p.Face.A] * p.Weight.A - v[p.Face.B] * p.Weight.B - v[p.Face.C] * p.Weight.C;
    }

    private static void Apply(Point p, Vector3D impulse)
    {
        if (impulse == Vector3D.Zero)
            return;
        p.From.Velocities[p.Node] += impulse * (1 / p.From.Masses[p.Node]);
        var (v, m) = (p.To.Velocities, p.To.Masses);
        v[p.Face.A] -= impulse * (p.Weight.A / m[p.Face.A]);
        v[p.Face.B] -= impulse * (p.Weight.B / m[p.Face.B]);
        v[p.Face.C] -= impulse * (p.Weight.C / m[p.Face.C]);
        p.From.Changed = p.To.Changed = true;
    }

    private static void Find(FemTouching from, FemTouching to, List<Point> found)
    {
        var x = to.Positions;
        var normals = Normals(to).Normals;
        var areas = Normals(from).Areas;
        var reach = to.Thickness;
        var size = 2 * reach;
        (int, int, int) Key(Vector3D p) => ((int)Math.Floor(p.X / size), (int)Math.Floor(p.Y / size), (int)Math.Floor(p.Z / size));
        Vector3D low = new(double.MaxValue, double.MaxValue, double.MaxValue), high = -low;
        foreach (var n in from.Skin.Nodes)
        {
            var p = from.Positions[n];
            low = new(Math.Min(low.X, p.X), Math.Min(low.Y, p.Y), Math.Min(low.Z, p.Z));
            high = new(Math.Max(high.X, p.X), Math.Max(high.Y, p.Y), Math.Max(high.Z, p.Z));
        }
        var buckets = new Dictionary<(int, int, int), List<(int A, int B, int C)>>();
        foreach (var t in to.Skin.Triangles)
        {
            Vector3D a = x[t.A], b = x[t.B], c = x[t.C];
            Vector3D min = new(Math.Min(a.X, Math.Min(b.X, c.X)) - reach, Math.Min(a.Y, Math.Min(b.Y, c.Y)) - reach, Math.Min(a.Z, Math.Min(b.Z, c.Z)) - reach);
            Vector3D max = new(Math.Max(a.X, Math.Max(b.X, c.X)) + reach, Math.Max(a.Y, Math.Max(b.Y, c.Y)) + reach, Math.Max(a.Z, Math.Max(b.Z, c.Z)) + reach);
            if (min.X > high.X || min.Y > high.Y || min.Z > high.Z || max.X < low.X || max.Y < low.Y || max.Z < low.Z)
                continue;
            var (i0, j0, k0) = Key(min);
            var (i1, j1, k1) = Key(max);
            // 面が要素の何十倍にも伸びたのは、計算が壊れた時である。
            if (i1 - i0 > 32 || j1 - j0 > 32 || k1 - k0 > 32)
                throw new InvalidOperationException("網目が壊れて、接触を調べられません。");
            for (var i = i0; i <= i1; i++)
            for (var j = j0; j <= j1; j++)
            for (var k = k0; k <= k1; k++)
            {
                if (!buckets.TryGetValue((i, j, k), out var list))
                    buckets[(i, j, k)] = list = [];
                list.Add(t);
            }
        }
        if (buckets.Count == 0)
            return;
        foreach (var n in from.Skin.Nodes)
        {
            var p = from.Positions[n];
            if (!buckets.TryGetValue(Key(p), out var near))
                continue;
            var best = reach;
            var chosen = default((int A, int B, int C));
            var weight = (0.0, 0.0, 0.0);
            var closest = Vector3D.Zero;
            foreach (var t in near)
            {
                var w = Weights(p, x[t.A], x[t.B], x[t.C]);
                var q = x[t.A] * w.Item1 + x[t.B] * w.Item2 + x[t.C] * w.Item3;
                var d = (p - q).Length;
                if (d < best)
                    (best, chosen, weight, closest) = (d, t, w, q);
            }
            if (best >= reach)
                continue;
            var face = Vector3D.Cross(x[chosen.B] - x[chosen.A], x[chosen.C] - x[chosen.A]).Normalized();
            var off = p - closest;
            var outside = Vector3D.Dot(off, face) > 0;
            if (outside)
                continue;
            // 力は、節点から向き normal に延ばした線が面と交わる所に返す。一直線上の作用と反作用は、角運動量を変えない。
            var normal = (normals[chosen.A] * weight.Item1 + normals[chosen.B] * weight.Item2 + normals[chosen.C] * weight.Item3).Normalized();
            var least = double.MaxValue;
            foreach (var t in near)
                if (Crossing(p, normal, x[t.A], x[t.B], x[t.C]) is var (along, w) && Math.Abs(along) < Math.Abs(least))
                    (least, chosen, weight) = (along, t, w);
            if (Math.Abs(least) > reach)
                continue;
            var point = new Point { From = from, To = to, Node = n, Face = chosen, Weight = weight, Normal = normal,
                Depth = Math.Max(0, least), Share = areas[n] / (from.Thickness * from.Thickness) };
            var (m, w3) = (to.Masses, weight);
            point.Inverse = 1 / from.Masses[n] + w3.Item1 * w3.Item1 / m[chosen.A] + w3.Item2 * w3.Item2 / m[chosen.B] + w3.Item3 * w3.Item3 / m[chosen.C];
            found.Add(point);
        }
    }

    /// <summary>
    /// 節点ごとの、滑らかにした外向きの向き（周りの三角形の面積で重み付けした平均）と、受け持つ面積。
    /// 三角形1枚の向きで押すと、網目の凹凸の向きがそのまま力の向きになり、摩擦が無くても回転が付く。
    /// </summary>
    private static (Vector3D[] Normals, double[] Areas) Normals(FemTouching t)
    {
        var x = t.Positions;
        var (sum, area) = (new Vector3D[x.Length], new double[x.Length]);
        foreach (var (a, b, c) in t.Skin.Triangles)
        {
            var n = Vector3D.Cross(x[b] - x[a], x[c] - x[a]);
            foreach (var i in (ReadOnlySpan<int>)[a, b, c])
            {
                sum[i] += n;
                area[i] += n.Length / 6;
            }
        }
        foreach (var i in t.Skin.Nodes)
            sum[i] = sum[i].Normalized();
        return (sum, area);
    }

    /// <summary>p を通る向き direction の直線が三角形と交わる所: p からの距離（向きの側が正）と重心座標。交わらなければ null。</summary>
    private static (double Along, (double, double, double) Weight)? Crossing(Vector3D p, Vector3D direction, Vector3D a, Vector3D b, Vector3D c)
    {
        Vector3D e1 = b - a, e2 = c - a, h = Vector3D.Cross(direction, e2);
        var det = Vector3D.Dot(e1, h);
        if (Math.Abs(det) <= 1e-12 * e1.Length * e2.Length)
            return null;
        var o = p - a;
        var u = Vector3D.Dot(o, h) / det;
        var g = Vector3D.Cross(o, e1);
        var v = Vector3D.Dot(direction, g) / det;
        // 隣の三角形との境で、どちらにも入らないことを防ぐ余裕。
        const double slack = 1e-9;
        if (u < -slack || v < -slack || u + v > 1 + slack)
            return null;
        return (Vector3D.Dot(e2, g) / det, (1 - u - v, u, v));
    }

    /// <summary>三角形の上の、p に最も近い点の重心座標。</summary>
    private static (double, double, double) Weights(Vector3D p, Vector3D a, Vector3D b, Vector3D c)
    {
        Vector3D ab = b - a, ac = c - a, ap = p - a;
        double d1 = Vector3D.Dot(ab, ap), d2 = Vector3D.Dot(ac, ap);
        if (d1 <= 0 && d2 <= 0)
            return (1, 0, 0);
        var bp = p - b;
        double d3 = Vector3D.Dot(ab, bp), d4 = Vector3D.Dot(ac, bp);
        if (d3 >= 0 && d4 <= d3)
            return (0, 1, 0);
        var vc = d1 * d4 - d3 * d2;
        if (vc <= 0 && d1 >= 0 && d3 <= 0)
        {
            var v = d1 / (d1 - d3);
            return (1 - v, v, 0);
        }
        var cp = p - c;
        double d5 = Vector3D.Dot(ab, cp), d6 = Vector3D.Dot(ac, cp);
        if (d6 >= 0 && d5 <= d6)
            return (0, 0, 1);
        var vb = d5 * d2 - d1 * d6;
        if (vb <= 0 && d2 >= 0 && d6 <= 0)
        {
            var w = d2 / (d2 - d6);
            return (1 - w, 0, w);
        }
        var va = d3 * d6 - d5 * d4;
        if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0)
        {
            var w = (d4 - d3) / (d4 - d3 + (d5 - d6));
            return (0, 1 - w, w);
        }
        var sum = 1 / (va + vb + vc);
        return (1 - (vb + vc) * sum, vb * sum, vc * sum);
    }
}
