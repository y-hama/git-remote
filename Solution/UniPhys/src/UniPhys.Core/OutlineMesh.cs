namespace UniPhys.Core;

/// <summary>
/// 重なり合う閉じたメッシュを1つにまとめた、外側の面。凹みや穴も残す。
/// 格子の線がメッシュを横切る位置と向きを調べ、格子の区画ごとに、それらの面に最も合う点を1つ置いてつなぐ（dual contouring）。
/// 面が交わる角も、格子の線の上に無くても、とがったまま表せる。
/// </summary>
public static class OutlineMesh
{
    /// <summary>これより狭いすき間は、ふさがっているとみなす [格子の幅]。格子の点がまばらに入り、虫食いの穴ができるのを防ぐ。</summary>
    private const double closed = 0.5;
    /// <summary>平らな所の三角形をまとめる時に許すずれ [格子の幅]。</summary>
    private const double merged = 0.1;

    /// <summary>なめらかにつなぐ面がある時の merged。くぼんだ丸い面は、三角形が大きいと、ざらついて見える。</summary>
    private const double mergedSmooth = 0.04;

    /// <summary>置く点が、区画からはみ出してよい長さ [格子の幅]。斜めの辺や角が隣の区画にある時、区画の中に留めると、辺が欠けて見える。</summary>
    private const double slack = 1;

    /// <summary>1本の線が、形に入る所か出る所。</summary>
    private readonly record struct Crossing(double At, bool Enter, Vector3D Normal);

    /// <param name="parts">形ごとのメッシュ。閉じていて、外側から見て反時計回りのもの。</param>
    /// <param name="step">格子の幅。これより薄い所や細い所は、表せないことがある。</param>
    /// <exception cref="MeshFormatException">体積が無い。</exception>
    public static Mesh Of(IReadOnlyList<Mesh> parts, double step) => Of(parts, step, []);

    /// <param name="bridges">形の間を埋める部分。どれも、すべての形を囲む直方体に収まるもの。</param>
    internal static Mesh Of(IReadOnlyList<Mesh> parts, double step, IReadOnlyList<Bridge> bridges)
    {
        var points = parts.SelectMany(p => p.Vertices);
        var (low, high) = (new Vector3D(points.Min(p => p.X), points.Min(p => p.Y), points.Min(p => p.Z)), new Vector3D(points.Max(p => p.X), points.Max(p => p.Y), points.Max(p => p.Z)));
        // 切りのよい寸法の面や辺と格子の線が重ならないよう、半端な量だけずらす。
        double[] origin = [low.X - 1.37129 * step, low.Y - 1.41371 * step, low.Z - 1.33713 * step];
        int[] count = [.. new[] { high.X - origin[0], high.Y - origin[1], high.Z - origin[2] }.Select(length => (int)Math.Ceiling(length / step) + 2)];
        int Node(int x, int y, int z) => x + count[0] * (y + count[1] * z);

        var inside = new bool[count[0] * count[1] * count[2]];
        var fills = bridges.Select(b => new Fill(b, origin, count, step)).ToArray();
        var lines = new Crossing[3][][];
        for (var a = 0; a < 3; a++)
        {
            lines[a] = Cast(parts, fills, a, origin, count, step);
            var (u, v) = ((a + 1) % 3, (a + 2) % 3);
            var at = new int[3];
            for (var k = 0; k < count[v]; k++)
                for (var j = 0; j < count[u]; j++)
                {
                    var line = lines[a][j + count[u] * k];
                    for (var i = 0; i + 1 < line.Length; i += 2)
                        for (var n = (int)Math.Ceiling((line[i].At - origin[a]) / step); n < count[a] && origin[a] + n * step < line[i + 1].At; n++)
                        {
                            (at[a], at[u], at[v]) = (n, j, k);
                            inside[Node(at[0], at[1], at[2])] = true;
                        }
                }
        }

        var vertices = new List<Vector3D>();
        var cells = new Dictionary<int, int[]>();
        for (var z = 0; z + 1 < count[2]; z++)
            for (var y = 0; y + 1 < count[1]; y++)
                for (var x = 0; x + 1 < count[0]; x++)
                {
                    var corners = 0;
                    for (var c = 0; c < 8; c++)
                        if (inside[Node(x + (c & 1), y + (c >> 1 & 1), z + (c >> 2))])
                            corners |= 1 << c;
                    if (corners is not 0 and not 255)
                        cells.Add(Node(x, y, z), Place([x, y, z], corners, lines, origin, count, step, vertices));
                }

        // 内と外を分ける格子の辺ごとに、まわりの4つの区画の点を結ぶ。
        var triangles = new List<(int, int, int)>();
        for (var a = 0; a < 3; a++)
        {
            var (u, v) = ((a + 1) % 3, (a + 2) % 3);
            int[] at = new int[3], next = new int[3];
            for (at[2] = 0; at[2] < count[2]; at[2]++)
                for (at[1] = 0; at[1] < count[1]; at[1]++)
                    for (at[0] = 0; at[0] < count[0]; at[0]++)
                    {
                        if (at[a] + 1 >= count[a])
                            continue;
                        at.CopyTo(next, 0);
                        next[a]++;
                        var from = inside[Node(at[0], at[1], at[2])];
                        if (from == inside[Node(next[0], next[1], next[2])])
                            continue;
                        int Corner(int du, int dv)
                        {
                            at.CopyTo(next, 0);
                            next[u] -= du;
                            next[v] -= dv;
                            return cells[Node(next[0], next[1], next[2])][4 * a + du + 2 * dv];
                        }
                        var (p, q, r, s) = (Corner(1, 1), Corner(0, 1), Corner(0, 0), Corner(1, 0));
                        if (!from)
                            (q, s) = (s, q);
                        // 折れ目が四角形を横切る時は、折れ目に沿って分ける。
                        if (Bend(vertices, (p, q, r), (p, r, s)) >= Bend(vertices, (q, r, s), (q, s, p)))
                            triangles.AddRange([(p, q, r), (p, r, s)]);
                        else
                            triangles.AddRange([(q, r, s), (q, s, p)]);
                    }
        }
        if (triangles.Count == 0)
            throw new MeshFormatException(new("体積の無い形からは、輪郭のメッシュを作れません", "An outline mesh needs a shape with volume"));
        return MeshSimplifier.Merge(new([.. vertices], [.. triangles]), (bridges.Count > 0 ? mergedSmooth : merged) * step);
    }

    /// <summary>軸 a に沿う格子の線ごとに、どれかの形の中にある区間を、入る所と出る所の組にして並べる。</summary>
    private static Crossing[][] Cast(IReadOnlyList<Mesh> parts, IReadOnlyList<Fill> fills, int a, double[] origin, int[] count, double step)
    {
        var (u, v) = ((a + 1) % 3, (a + 2) % 3);
        var found = new List<Crossing>?[count[u] * count[v]];
        foreach (var part in parts)
            foreach (var t in part.Triangles)
            {
                var (p, q, r) = (part.Vertices[t.A], part.Vertices[t.B], part.Vertices[t.C]);
                var normal = Vector3D.Cross(q - p, r - p);
                if (normal.Length == 0 || Along(normal, a) == 0)
                    continue;
                (double U, double V) A = (Along(p, u), Along(p, v)), B = (Along(q, u), Along(q, v)), C = (Along(r, u), Along(r, v));
                int First(double least, int axis) => (int)Math.Ceiling((least - origin[axis]) / step);
                int Last(double most, int axis) => (int)Math.Floor((most - origin[axis]) / step);
                for (var k = First(Math.Min(A.V, Math.Min(B.V, C.V)), v); k <= Last(Math.Max(A.V, Math.Max(B.V, C.V)), v); k++)
                    for (var j = First(Math.Min(A.U, Math.Min(B.U, C.U)), u); j <= Last(Math.Max(A.U, Math.Max(B.U, C.U)), u); j++)
                    {
                        var at = (U: origin[u] + j * step, V: origin[v] + k * step);
                        var side = Left(A, B, at);
                        if (side != Left(B, C, at) || side != Left(C, A, at))
                            continue;
                        var depth = Along(p, a) - ((at.U - A.U) * Along(normal, u) + (at.V - A.V) * Along(normal, v)) / Along(normal, a);
                        (found[j + count[u] * k] ??= []).Add(new(depth, Along(normal, a) < 0, normal.Normalized()));
                    }
            }
        foreach (var fill in fills)
            fill.Cast(a, found);

        return [.. found.Select(list =>
        {
            if (list is null)
                return [];
            list.Sort((x, y) => x.At.CompareTo(y.At));
            var line = new List<Crossing>();
            var depth = 0;
            foreach (var c in list)
            {
                var before = depth;
                depth += c.Enter ? 1 : -1;
                if (before <= 0 && depth > 0)
                {
                    if (line.Count > 0 && c.At - line[^1].At < closed * step)
                        line.RemoveAt(line.Count - 1);
                    else
                        line.Add(c);
                }
                else if (before > 0 && depth <= 0)
                    line.Add(c);
            }
            return line.ToArray();
        })];
    }

    /// <summary>形の間を埋める部分を、格子の点で調べたもの。</summary>
    private sealed class Fill
    {
        private readonly Bridge bridge;
        private readonly double[] origin;
        private readonly int[] count, low, size;
        private readonly double step;
        private readonly bool[] inside;

        public Fill(Bridge bridge, double[] origin, int[] count, double step)
        {
            (this.bridge, this.origin, this.count, this.step) = (bridge, origin, count, step);
            // 形の外の点まで1つ広げて調べ、端の面も、正しい位置で切る。
            low = [.. Enumerable.Range(0, 3).Select(a => Math.Max(0, (int)Math.Floor((Along(bridge.Low, a) - origin[a]) / step)))];
            size = [.. Enumerable.Range(0, 3).Select(a => Math.Max(0, Math.Min(count[a] - 1, (int)Math.Ceiling((Along(bridge.High, a) - origin[a]) / step)) - low[a] + 1))];
            inside = new bool[size[0] * size[1] * size[2]];
            Parallel.For(0, size[2], z =>
            {
                for (var y = 0; y < size[1]; y++)
                    for (var x = 0; x < size[0]; x++)
                        inside[x + size[0] * (y + size[1] * z)] = bridge.Contains(At(low[0] + x, low[1] + y, low[2] + z));
            });
            KeepLinks();
        }

        /// <summary>2つの形をつなぐ所と、そこから続く所だけを残す。つなぎ目から離れた、形そのものの凹みは埋めない。</summary>
        private void KeepLinks()
        {
            var kept = new bool[inside.Length];
            var queue = new Queue<int>();
            int[] stride = [1, size[0], size[0] * size[1]];
            for (var i = 0; i < inside.Length; i++)
                if (inside[i] && bridge.Links(At(low[0] + i % size[0], low[1] + i / stride[1] % size[1], low[2] + i / stride[2])))
                {
                    kept[i] = true;
                    queue.Enqueue(i);
                }
            while (queue.TryDequeue(out var i))
                for (var a = 0; a < 3; a++)
                {
                    var at = i / stride[a] % size[a];
                    foreach (var (next, there) in new[] { (i - stride[a], at > 0), (i + stride[a], at + 1 < size[a]) })
                        if (there && inside[next] && !kept[next])
                        {
                            kept[next] = true;
                            queue.Enqueue(next);
                        }
                }
            kept.CopyTo(inside, 0);
        }

        private Vector3D At(double x, double y, double z) => new(origin[0] + x * step, origin[1] + y * step, origin[2] + z * step);

        /// <summary>軸 a に沿う線が、埋める部分に入る所と出る所を加える。</summary>
        public void Cast(int a, List<Crossing>?[] found)
        {
            var (u, v) = ((a + 1) % 3, (a + 2) % 3);
            // 線ごとに別の場所へ書くので、並べて調べてよい。
            Parallel.For(0, size[v], row =>
            {
                var at = new int[3];
                at[v] = row;
                for (at[u] = 0; at[u] < size[u]; at[u]++)
                {
                    Vector3D Point(double n)
                    {
                        var p = new double[3];
                        (p[a], p[u], p[v]) = (low[a] + n, low[u] + at[u], low[v] + at[v]);
                        return At(p[0], p[1], p[2]);
                    }
                    // 調べた範囲の外は、埋めないものとして閉じる。そこはどちらかの形の中なので、見えない。
                    var before = false;
                    for (var n = 0; n <= size[a]; n++)
                    {
                        at[a] = n;
                        var now = n < size[a] && inside[at[0] + size[0] * (at[1] + size[1] * at[2])];
                        if (before != now)
                        {
                            var (from, to) = ((double)n - 1, (double)n);
                            if (n > 0 && n < size[a])
                                for (var i = 0; i < 10; i++)
                                {
                                    var middle = (from + to) / 2;
                                    if (bridge.Contains(Point(middle)) == before)
                                        from = middle;
                                    else
                                        to = middle;
                                }
                            var place = (from + to) / 2;
                            var normal = bridge.Normal(Point(place));
                            // 球の跡でない境は、どちらかの形の面と重なるか、その中にある。形の面だけが残るよう、内側へ引く。
                            if (normal is null)
                                place += now ? 0.1 : -0.1;
                            (found[low[u] + at[u] + count[u] * (low[v] + at[v])] ??= []).Add(new(origin[a] + (low[a] + place) * step, now, normal ?? default));
                        }
                        before = now;
                    }
                }
            });
        }
    }

    private static double Along(Vector3D v, int axis) => axis switch { 0 => v.X, 1 => v.Y, _ => v.Z };

    /// <summary>点が辺 a→b の左にあるか。a と b を入れ替えると必ず逆の答えになり、辺を共有する三角形の一方だけに数えられる。</summary>
    private static bool Left((double U, double V) a, (double U, double V) b, (double U, double V) p)
    {
        var flip = a.U > b.U || a.U == b.U && a.V > b.V;
        if (flip)
            (a, b) = (b, a);
        return (b.U - a.U) * (p.V - a.V) - (b.V - a.V) * (p.U - a.U) > 0 != flip;
    }

    private static double Bend(List<Vector3D> at, (int A, int B, int C) s, (int A, int B, int C) t)
    {
        Vector3D Normal((int A, int B, int C) x) => Vector3D.Cross(at[x.B] - at[x.A], at[x.C] - at[x.A]);
        var (m, n) = (Normal(s), Normal(t));
        var size = m.Length * n.Length;
        return size > 0 ? Vector3D.Dot(m, n) / size : -1;
    }

    /// <summary>1つの区画に点を置く。区画の中で面が離れていれば、面ごとに分けて置く。</summary>
    /// <param name="corners">形の中にある角。角の番号は、X、Y、Z の順のビット。</param>
    /// <returns>区画の辺の番号から、点の番号。辺の番号は、4 × 軸 + 次の軸の側 + 2 × その次の軸の側。</returns>
    private static int[] Place(int[] cell, int corners, Crossing[][][] lines, double[] origin, int[] count, double step, List<Vector3D> vertices)
    {
        bool Inside(int corner) => (corners >> corner & 1) != 0;
        var group = Enumerable.Range(0, 12).ToArray();
        void Join(int e, int f)
        {
            var (from, to) = (group[e], group[f]);
            for (var i = 0; i < 12; i++)
                if (group[i] == from)
                    group[i] = to;
        }
        // 区画の面の上で、内と外を分ける線がどの辺からどの辺へ通るかを決める。斜め向かいの2つの角だけが中にある時は、角を切り離す。
        // 面の4つの角だけで決まるので、隣の区画でも同じ答えになり、すき間ができない。
        for (var a = 0; a < 3; a++)
            for (var side = 0; side < 2; side++)
            {
                var (u, v) = ((a + 1) % 3, (a + 2) % 3);
                int Corner(int i) => side << a | (i is 1 or 2 ? 1 << u : 0) | (i is 2 or 3 ? 1 << v : 0);
                // 角 i と i + 1 の間の辺。
                int Edge(int i) => i % 2 == 0 ? 4 * u + (i == 0 ? 0 : 1) + 2 * side : 4 * v + side + 2 * (i == 1 ? 1 : 0);
                int[] cut = [.. Enumerable.Range(0, 4).Where(i => Inside(Corner(i)) != Inside(Corner((i + 1) % 4)))];
                if (cut.Length == 2)
                    Join(Edge(cut[0]), Edge(cut[1]));
                else if (cut.Length == 4)
                    for (var i = 0; i < 4; i++)
                        if (Inside(Corner(i)))
                            Join(Edge(i), Edge((i + 3) % 4));
            }

        var result = new int[12];
        Array.Fill(result, -1);
        var planes = new List<(Vector3D Point, Vector3D? Normal)>();
        for (var g = 0; g < 12; g++)
        {
            planes.Clear();
            for (var e = 0; e < 12; e++)
            {
                if (group[e] != g)
                    continue;
                var (a, du, dv) = (e / 4, e & 1, e >> 1 & 1);
                var (u, v) = ((a + 1) % 3, (a + 2) % 3);
                var from = du << u | dv << v;
                if (Inside(from) == Inside(from | 1 << a))
                    continue;
                var start = origin[a] + cell[a] * step;
                (double At, Vector3D? Normal) hit = (start + 0.5 * step, null);
                foreach (var c in lines[a][cell[u] + du + count[u] * (cell[v] + dv)])
                    if (c.Enter != Inside(from) && c.At >= start && c.At <= start + step)
                        hit = (c.At, c.Normal);
                var p = new double[3];
                (p[a], p[u], p[v]) = (hit.At, origin[u] + (cell[u] + du) * step, origin[v] + (cell[v] + dv) * step);
                planes.Add((new(p[0], p[1], p[2]), hit.Normal));
                result[e] = vertices.Count;
            }
            if (planes.Count > 0)
                vertices.Add(Fit(planes, new(origin[0] + cell[0] * step, origin[1] + cell[1] * step, origin[2] + cell[2] * step), step));
        }
        return result;
    }

    /// <summary>どの面からも近い点。面だけでは決まらない向きには、横切った点の平均から動かさない。</summary>
    private static Vector3D Fit(List<(Vector3D Point, Vector3D? Normal)> planes, Vector3D low, double step)
    {
        var middle = planes.Aggregate(Vector3D.Zero, (sum, p) => sum + p.Point) * (1.0 / planes.Count);
        var m = new double[3, 3];
        var right = Vector3D.Zero;
        foreach (var (point, normal) in planes)
            if (normal is { } n)
            {
                for (var i = 0; i < 3; i++)
                    for (var j = 0; j < 3; j++)
                        m[i, j] += Along(n, i) * Along(n, j);
                right += n * Vector3D.Dot(n, point - middle);
            }
        var axes = Eigen(m);
        var most = Math.Max(m[0, 0], Math.Max(m[1, 1], m[2, 2]));
        var place = middle;
        for (var i = 0; i < 3; i++)
            // 曲面では、わずかに向きの違う面が並ぶ。その交点まで動かすと点が飛び出すので、はっきり違う向きだけを使う。
            if (m[i, i] > 0.05 * most && most > 0)
                place += axes[i] * (Vector3D.Dot(axes[i], right) / m[i, i]);
        double Clamp(double x, double from) => Math.Clamp(x, from - slack * step, from + (1 + slack) * step);
        return new(Clamp(place.X, low.X), Clamp(place.Y, low.Y), Clamp(place.Z, low.Z));
    }

    /// <summary>対称な行列の固有ベクトル（Jacobi 法）。m は対角になり、固有値が残る。</summary>
    private static Vector3D[] Eigen(double[,] m)
    {
        double[,] v = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
        for (var round = 0; round < 12; round++)
            for (var (p, n) = (0, 0); n < 3; n++)
            {
                (p, var q) = n switch { 0 => (0, 1), 1 => (0, 2), _ => (1, 2) };
                if (Math.Abs(m[p, q]) < 1e-15 * (Math.Abs(m[p, p]) + Math.Abs(m[q, q])))
                    continue;
                var theta = (m[q, q] - m[p, p]) / (2 * m[p, q]);
                var t = (theta >= 0 ? 1 : -1) / (Math.Abs(theta) + Math.Sqrt(theta * theta + 1));
                var c = 1 / Math.Sqrt(t * t + 1);
                var s = t * c;
                for (var k = 0; k < 3; k++)
                    (m[k, p], m[k, q]) = (c * m[k, p] - s * m[k, q], s * m[k, p] + c * m[k, q]);
                for (var k = 0; k < 3; k++)
                    (m[p, k], m[q, k]) = (c * m[p, k] - s * m[q, k], s * m[p, k] + c * m[q, k]);
                for (var k = 0; k < 3; k++)
                    (v[k, p], v[k, q]) = (c * v[k, p] - s * v[k, q], s * v[k, p] + c * v[k, q]);
            }
        return [new(v[0, 0], v[1, 0], v[2, 0]), new(v[0, 1], v[1, 1], v[2, 1]), new(v[0, 2], v[1, 2], v[2, 2])];
    }
}
