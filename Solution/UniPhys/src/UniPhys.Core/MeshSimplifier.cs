namespace UniPhys.Core;

/// <summary>形をほとんど変えずに、平らな所やまっすぐな辺の細かい三角形をまとめる。</summary>
public static class MeshSimplifier
{
    /// <summary>頂点のまわりの面からの距離の2乗の和を、位置の2次式で表したもの。</summary>
    private readonly record struct Quadric(double XX, double XY, double XZ, double YY, double YZ, double ZZ, double X, double Y, double Z, double C)
    {
        public static Quadric Plane(Vector3D n, double d) => new(n.X * n.X, n.X * n.Y, n.X * n.Z, n.Y * n.Y, n.Y * n.Z, n.Z * n.Z, n.X * d, n.Y * d, n.Z * d, d * d);
        public static Quadric operator +(Quadric a, Quadric b) => new(a.XX + b.XX, a.XY + b.XY, a.XZ + b.XZ, a.YY + b.YY, a.YZ + b.YZ, a.ZZ + b.ZZ, a.X + b.X, a.Y + b.Y, a.Z + b.Z, a.C + b.C);
        public double At(Vector3D p) => p.X * (XX * p.X + 2 * (XY * p.Y + XZ * p.Z + X)) + p.Y * (YY * p.Y + 2 * (YZ * p.Z + Y)) + p.Z * (ZZ * p.Z + 2 * Z) + C;
    }

    /// <summary>頂点を隣の頂点へ寄せて消すことを、元の面からのずれが小さい順に繰り返す。閉じたメッシュは閉じたまま残る。</summary>
    /// <param name="tolerance">元の面からのずれの上限。</param>
    public static Mesh Merge(Mesh mesh, double tolerance)
    {
        var origin = mesh.Vertices[0];
        Vector3D[] at = [.. mesh.Vertices.Select(v => (v - origin) * (1 / tolerance))];
        var triangles = mesh.Triangles.ToArray();
        var around = new List<int>[at.Length];
        for (var i = 0; i < at.Length; i++)
            around[i] = [];
        var error = new Quadric[at.Length];
        for (var t = 0; t < triangles.Length; t++)
        {
            var (a, b, c) = triangles[t];
            around[a].Add(t);
            around[b].Add(t);
            around[c].Add(t);
            var normal = Vector3D.Cross(at[b] - at[a], at[c] - at[a]);
            if (normal.Length < 1e-9)
                continue;
            normal = normal.Normalized();
            var plane = Quadric.Plane(normal, -Vector3D.Dot(normal, at[a]));
            error[a] += plane;
            error[b] += plane;
            error[c] += plane;
        }

        var version = new int[at.Length];
        var queue = new PriorityQueue<(int From, int To, int FromVersion, int ToVersion), double>();
        void Offer(int from, int to)
        {
            var cost = (error[from] + error[to]).At(at[to]);
            // ずれが同じなら短い辺から消し、三角形が細長くなりにくくする。
            if (cost <= 1)
                queue.Enqueue((from, to, version[from], version[to]), Math.Max(cost, 0) + 1e-6 * (at[from] - at[to]).Length);
        }
        HashSet<int> Neighbors(int v)
        {
            var set = new HashSet<int>();
            foreach (var t in around[v])
            {
                var (a, b, c) = triangles[t];
                set.Add(a);
                set.Add(b);
                set.Add(c);
            }
            set.Remove(v);
            return set;
        }
        for (var v = 0; v < at.Length; v++)
            foreach (var n in Neighbors(v))
                Offer(v, n);

        while (queue.TryDequeue(out var next, out _))
        {
            var (from, to, fromVersion, toVersion) = next;
            if (version[from] != fromVersion || version[to] != toVersion || !CanMove(from, to))
                continue;
            foreach (var t in around[from])
            {
                var (a, b, c) = triangles[t];
                if (a == to || b == to || c == to)
                {
                    foreach (var other in new[] { a, b, c })
                        if (other != from)
                            around[other].Remove(t);
                    continue;
                }
                triangles[t] = (a == from ? to : a, b == from ? to : b, c == from ? to : c);
                around[to].Add(t);
            }
            around[from].Clear();
            error[to] += error[from];
            version[from] = -1;
            version[to]++;
            foreach (var n in Neighbors(to))
            {
                Offer(to, n);
                Offer(n, to);
            }
        }

        bool CanMove(int from, int to)
        {
            // 隣どうしの頂点が、辺の両側の2つだけを共有していなければ、つぶすと面が重なる。
            var (mine, yours) = (Neighbors(from), Neighbors(to));
            // 閉じた面の頂点では、まわりの三角形と隣の頂点の数が等しい。違えば、面どうしが触れている所なので動かさない。
            if (mine.Count != around[from].Count || yours.Count != around[to].Count || mine.Count(yours.Contains) != 2 || around[from].Count(t => Has(t, to)) != 2)
                return false;
            foreach (var t in around[from])
            {
                if (Has(t, to))
                    continue;
                var (a, b, c) = triangles[t];
                var before = Vector3D.Cross(at[b] - at[a], at[c] - at[a]);
                Vector3D Place(int v) => at[v == from ? to : v];
                var after = Vector3D.Cross(Place(b) - Place(a), Place(c) - Place(a));
                // 三角形を裏返したり、つぶしたりしない。
                var longest = Math.Max((Place(b) - Place(a)).Length, Math.Max((Place(c) - Place(b)).Length, (Place(a) - Place(c)).Length));
                if (after.Length < 1e-3 * longest * longest && after.Length < before.Length || Vector3D.Dot(before, after) <= 0.5 * before.Length * after.Length)
                    return false;
            }
            return true;
        }
        bool Has(int t, int v) => triangles[t].A == v || triangles[t].B == v || triangles[t].C == v;

        var kept = new Dictionary<int, int>();
        var vertices = new List<Vector3D>();
        int Keep(int v)
        {
            if (!kept.TryGetValue(v, out var i))
            {
                kept.Add(v, i = vertices.Count);
                vertices.Add(mesh.Vertices[v]);
            }
            return i;
        }
        var alive = new HashSet<int>(around.SelectMany(l => l));
        var result = triangles.Where((_, t) => alive.Contains(t)).Select(t => (Keep(t.A), Keep(t.B), Keep(t.C))).ToArray();
        return new([.. vertices], result);
    }
}
