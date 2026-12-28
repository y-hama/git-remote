namespace UniPhys.Core;

/// <summary>三角形の集まりの上で、ある点に最も近い点を探す木。点の集まりは、つぶれた三角形として扱う。</summary>
public sealed class NearestSurface
{
    private const int leaf = 4;
    private readonly Vector3D[] vertices;
    private readonly (int A, int B, int C)[] triangles;
    /// <summary>三角形を囲む直方体と、葉なら三角形の範囲、枝なら2つめの子の番号（1つめは次の番号）。</summary>
    private readonly List<(Vector3D Low, Vector3D High, int First, int Count, int Second)> nodes = [];

    public NearestSurface(Mesh mesh)
    {
        vertices = [.. mesh.Vertices];
        triangles = [.. mesh.Triangles];
        if (triangles.Length > 0)
            Build(0, triangles.Length);
    }

    public NearestSurface(IReadOnlyList<Vector3D> points) : this(new Mesh([.. points], [.. Enumerable.Range(0, points.Count).Select(i => (i, i, i))])) { }

    public bool Empty => triangles.Length == 0;
    public Vector3D Low => nodes[0].Low;
    public Vector3D High => nodes[0].High;

    /// <summary>最も近い点。何も無ければ null。</summary>
    public Vector3D? Of(Vector3D p)
    {
        if (Empty)
            return null;
        var (best, found, at) = (double.PositiveInfinity, Vector3D.Zero, 0);
        Search(0, p, ref best, ref found, ref at);
        return found;
    }

    /// <summary>最も近い点と、その点がある三角形の外向きの単位法線。何も無ければ null。</summary>
    public (Vector3D Point, Vector3D Normal)? Face(Vector3D p)
    {
        if (Empty)
            return null;
        var (best, found, at) = (double.PositiveInfinity, Vector3D.Zero, 0);
        Search(0, p, ref best, ref found, ref at);
        var (a, b, c) = triangles[at];
        var n = Vector3D.Cross(vertices[b] - vertices[a], vertices[c] - vertices[a]);
        return (found, n.Length > 0 ? n.Normalized() : Vector3D.Zero);
    }

    /// <summary>
    /// すべての頂点と、隣り合う面の法線の内積が flat より小さい縁の上の点（間隔は spacing 以下）。法線は、隣り合う面の平均。
    /// </summary>
    public IEnumerable<(Vector3D Point, Vector3D Normal)> Sharp(double flat, double spacing)
    {
        // 同じ位置の頂点は、1つにまとめる。
        var size = Empty ? 1 : (High - Low).Length;
        var ids = new Dictionary<(long, long, long), int>();
        var at = new List<Vector3D>();
        int Id(int v)
        {
            var p = vertices[v] * (1e9 / size);
            var key = ((long)Math.Round(p.X), (long)Math.Round(p.Y), (long)Math.Round(p.Z));
            if (!ids.TryGetValue(key, out var id))
            {
                ids[key] = id = at.Count;
                at.Add(vertices[v]);
            }
            return id;
        }
        var edges = new Dictionary<(int, int), List<Vector3D>>();
        var corners = new SortedDictionary<int, List<Vector3D>>();
        foreach (var (a, b, c) in triangles)
        {
            var n = Vector3D.Cross(vertices[b] - vertices[a], vertices[c] - vertices[a]);
            if (n.Length == 0)
                continue;
            n = n.Normalized();
            var (i, j, k) = (Id(a), Id(b), Id(c));
            foreach (var v in new[] { i, j, k })
            {
                if (!corners.TryGetValue(v, out var sides))
                    corners[v] = sides = [];
                if (sides.All(m => Vector3D.Dot(n, m) < 1 - 1e-6))
                    sides.Add(n);
            }
            foreach (var (u, v) in new[] { (i, j), (j, k), (k, i) })
            {
                var key = (Math.Min(u, v), Math.Max(u, v));
                if (!edges.TryGetValue(key, out var faces))
                    edges[key] = faces = [];
                faces.Add(n);
            }
        }
        var found = new List<(Vector3D, Vector3D)>();
        foreach (var ((u, v), faces) in edges.OrderBy(e => e.Key))
        {
            if (faces.Count < 2 || faces.All(n => Vector3D.Dot(n, faces[0]) >= flat))
                continue;
            var normal = faces.Aggregate(Vector3D.Zero, (sum, n) => sum + n);
            if (normal.Length == 0)
                continue;
            normal = normal.Normalized();
            var steps = (int)Math.Ceiling((at[v] - at[u]).Length / spacing);
            for (var s = 1; s < steps; s++)
                found.Add((at[u] + (at[v] - at[u]) * ((double)s / steps), normal));
        }
        foreach (var (id, sides) in corners)
            if (sides.Aggregate(Vector3D.Zero, (sum, n) => sum + n) is { Length: > 0 } normal)
                found.Add((at[id], normal.Normalized()));
        return found;
    }

    public double Distance(Vector3D p) => Of(p) is { } q ? (p - q).Length : double.PositiveInfinity;

    /// <summary>最も近い点までの距離が range より短いか。</summary>
    public bool Within(Vector3D p, double range) => !Empty && Within(0, p, range * range);

    private bool Within(int node, Vector3D p, double square)
    {
        if (Outside(node, p) >= square)
            return false;
        var n = nodes[node];
        if (n.Count == 0)
        {
            var (one, two) = Outside(node + 1, p) <= Outside(n.Second, p) ? (node + 1, n.Second) : (n.Second, node + 1);
            return Within(one, p, square) || Within(two, p, square);
        }
        for (var i = n.First; i < n.First + n.Count; i++)
        {
            var q = OnTriangle(vertices[triangles[i].A], vertices[triangles[i].B], vertices[triangles[i].C], p);
            if (Vector3D.Dot(q - p, q - p) < square)
                return true;
        }
        return false;
    }

    /// <summary>点が、閉じた面の内側にあるか。Z の向きの線が面を横切る回数で調べる。</summary>
    public bool Contains(Vector3D p) => !Empty && Winding(0, p) > 0;

    private int Winding(int node, Vector3D p)
    {
        var n = nodes[node];
        if (p.X < n.Low.X || p.X > n.High.X || p.Y < n.Low.Y || p.Y > n.High.Y || p.Z > n.High.Z)
            return 0;
        if (n.Count == 0)
            return Winding(node + 1, p) + Winding(n.Second, p);
        var sum = 0;
        for (var i = n.First; i < n.First + n.Count; i++)
        {
            var (a, b, c) = (vertices[triangles[i].A], vertices[triangles[i].B], vertices[triangles[i].C]);
            var side = Left(a, b, p);
            if (side != Left(b, c, p) || side != Left(c, a, p))
                continue;
            var normal = Vector3D.Cross(b - a, c - a);
            if (normal.Z != 0 && a.Z - ((p.X - a.X) * normal.X + (p.Y - a.Y) * normal.Y) / normal.Z > p.Z)
                sum += normal.Z > 0 ? 1 : -1;
        }
        return sum;
    }

    /// <summary>上から見て、点が辺 a→b の左にあるか。a と b を入れ替えると必ず逆の答えになる。</summary>
    private static bool Left(Vector3D a, Vector3D b, Vector3D p)
    {
        var flip = a.X > b.X || a.X == b.X && a.Y > b.Y;
        if (flip)
            (a, b) = (b, a);
        return (b.X - a.X) * (p.Y - a.Y) - (b.Y - a.Y) * (p.X - a.X) > 0 != flip;
    }

    private int Build(int first, int count)
    {
        var (low, high) = (Vector3D.One * double.PositiveInfinity, Vector3D.One * double.NegativeInfinity);
        for (var i = first; i < first + count; i++)
            foreach (var v in new[] { vertices[triangles[i].A], vertices[triangles[i].B], vertices[triangles[i].C] })
            {
                low = new(Math.Min(low.X, v.X), Math.Min(low.Y, v.Y), Math.Min(low.Z, v.Z));
                high = new(Math.Max(high.X, v.X), Math.Max(high.Y, v.Y), Math.Max(high.Z, v.Z));
            }
        var index = nodes.Count;
        nodes.Add((low, high, first, count, 0));
        if (count <= leaf)
            return index;
        var size = high - low;
        Func<Vector3D, double> along = size.X >= size.Y && size.X >= size.Z ? v => v.X : size.Y >= size.Z ? v => v.Y : v => v.Z;
        Array.Sort(triangles, first, count, Comparer<(int A, int B, int C)>.Create((s, t) =>
            (along(vertices[s.A]) + along(vertices[s.B]) + along(vertices[s.C])).CompareTo(along(vertices[t.A]) + along(vertices[t.B]) + along(vertices[t.C]))));
        Build(first, count / 2);
        var second = Build(first + count / 2, count - count / 2);
        nodes[index] = (low, high, 0, 0, second);
        return index;
    }

    private double Outside(int node, Vector3D p)
    {
        var (low, high, _, _, _) = nodes[node];
        var x = Math.Max(0, Math.Max(low.X - p.X, p.X - high.X));
        var y = Math.Max(0, Math.Max(low.Y - p.Y, p.Y - high.Y));
        var z = Math.Max(0, Math.Max(low.Z - p.Z, p.Z - high.Z));
        return x * x + y * y + z * z;
    }

    private void Search(int node, Vector3D p, ref double best, ref Vector3D found, ref int at)
    {
        var n = nodes[node];
        if (n.Count > 0)
        {
            for (var i = n.First; i < n.First + n.Count; i++)
            {
                var q = OnTriangle(vertices[triangles[i].A], vertices[triangles[i].B], vertices[triangles[i].C], p);
                var d = Vector3D.Dot(q - p, q - p);
                if (d < best)
                    (best, found, at) = (d, q, i);
            }
            return;
        }
        var (one, two) = (node + 1, n.Second);
        var (near, far) = (Outside(one, p), Outside(two, p));
        if (near > far)
            (one, two, near, far) = (two, one, far, near);
        if (near < best)
            Search(one, p, ref best, ref found, ref at);
        if (far < best)
            Search(two, p, ref best, ref found, ref at);
    }

    /// <summary>三角形の上で、点に最も近い点。</summary>
    private static Vector3D OnTriangle(Vector3D a, Vector3D b, Vector3D c, Vector3D p)
    {
        var (ab, ac, ap) = (b - a, c - a, p - a);
        var (d1, d2) = (Vector3D.Dot(ab, ap), Vector3D.Dot(ac, ap));
        if (d1 <= 0 && d2 <= 0)
            return a;
        var bp = p - b;
        var (d3, d4) = (Vector3D.Dot(ab, bp), Vector3D.Dot(ac, bp));
        if (d3 >= 0 && d4 <= d3)
            return b;
        var vc = d1 * d4 - d3 * d2;
        if (vc <= 0 && d1 >= 0 && d3 <= 0)
            return a + ab * (d1 / (d1 - d3));
        var cp = p - c;
        var (d5, d6) = (Vector3D.Dot(ab, cp), Vector3D.Dot(ac, cp));
        if (d6 >= 0 && d5 <= d6)
            return c;
        var vb = d5 * d2 - d1 * d6;
        if (vb <= 0 && d2 >= 0 && d6 <= 0)
            return a + ac * (d2 / (d2 - d6));
        var va = d3 * d6 - d5 * d4;
        if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0)
            return b + (c - b) * ((d4 - d3) / (d4 - d3 + d5 - d6));
        var sum = va + vb + vc;
        return sum == 0 ? a : a + ab * (vb / sum) + ac * (vc / sum);
    }
}
