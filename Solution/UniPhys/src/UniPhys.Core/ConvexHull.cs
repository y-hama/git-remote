namespace UniPhys.Core;

/// <summary>点の集まりをすべて含む、最も小さい凸の形（凸包）。</summary>
public static class ConvexHull
{
    /// <summary>点を置き直す格子の細かさ。STL の座標（FP32）と同じ程度にする。</summary>
    private const long grid = 1 << 24;
    /// <summary>面からこれより離れていない点は、面の上にあるとみなす [格子の幅]。平らな面に、丸め誤差による細い三角形を作らないため。</summary>
    private const double flat = 8;

    private readonly record struct Point(long X, long Y, long Z)
    {
        public static Point operator -(Point a, Point b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
        public static Point Cross(Point a, Point b) => new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
        public static Int128 Dot(Point a, Point b) => (Int128)a.X * b.X + (Int128)a.Y * b.Y + (Int128)a.Z * b.Z;
        public double Length => Math.Sqrt((double)X * X + (double)Y * Y + (double)Z * Z);
    }

    private sealed class Face(int a, int b, int c, Point corner, Point normal)
    {
        public readonly int[] Corners = [a, b, c];
        public readonly List<int> Outside = [];
        public bool Removed;
        /// <summary>面からの高さに比例する値。桁あふれも丸めも無いので、符号は必ず正しい。</summary>
        public Int128 Height(Point p) => Point.Dot(normal, p - corner);
        public bool IsOutside(Point p) => (double)Height(p) > flat * normal.Length;
    }

    /// <exception cref="MeshFormatException">点がすべて1つの平面の上にある。</exception>
    public static Mesh Of(IReadOnlyList<Vector3D> points)
    {
        if (points.Count == 0)
            throw NoVolume();
        var low = new Vector3D(points.Min(p => p.X), points.Min(p => p.Y), points.Min(p => p.Z));
        var size = new Vector3D(points.Max(p => p.X), points.Max(p => p.Y), points.Max(p => p.Z)) - low;
        var step = Math.Max(size.X, Math.Max(size.Y, size.Z)) / grid;
        if (!(step > 0) || !double.IsFinite(step))
            throw NoVolume();
        // 整数の格子に置き直し、点が面のどちら側にあるかを誤差なしで決める。平らな面に多くの点が並んでも、形が破れない。
        var index = new Dictionary<Point, int>();
        for (var i = 0; i < points.Count; i++)
            index.TryAdd(new((long)Math.Round((points[i].X - low.X) / step), (long)Math.Round((points[i].Y - low.Y) / step), (long)Math.Round((points[i].Z - low.Z) / step)), i);
        Point[] at = [.. index.Keys];

        // 初めの四面体は、できるだけ大きくとる。
        int Farthest(Func<Point, double> measure) => Enumerable.Range(0, at.Length).MaxBy(i => measure(at[i]));
        var a = Farthest(p => -p.X);
        var b = Farthest(p => (p - at[a]).Length);
        var c = Farthest(p => Point.Cross(at[b] - at[a], p - at[a]).Length);
        var normal = Point.Cross(at[b] - at[a], at[c] - at[a]);
        var d = Farthest(p => Math.Abs((double)Point.Dot(normal, p - at[a])));
        var side = Point.Dot(normal, at[d] - at[a]);
        if (Math.Abs((double)side) <= flat * normal.Length)
            throw NoVolume();
        if (side > 0)
            (b, c) = (c, b);

        var faces = new List<Face>();
        var pending = new Stack<Face>();
        // 向きのある辺から、その辺を持つ面を引く。隣の面は、逆向きの辺を持つ。
        var edges = new Dictionary<(int, int), Face>();
        Face Add(int i, int j, int k)
        {
            var face = new Face(i, j, k, at[i], Point.Cross(at[j] - at[i], at[k] - at[i]));
            (edges[(i, j)], edges[(j, k)], edges[(k, i)]) = (face, face, face);
            faces.Add(face);
            return face;
        }
        void Share(IEnumerable<int> candidates, List<Face> among)
        {
            foreach (var i in candidates)
                among.Find(f => f.IsOutside(at[i]))?.Outside.Add(i);
            foreach (var face in among)
                if (face.Outside.Count > 0)
                    pending.Push(face);
        }
        Share(Enumerable.Range(0, at.Length), [Add(a, b, c), Add(a, c, d), Add(c, b, d), Add(b, a, d)]);

        // 面の外にある最も遠い点を取り込み、その点から見える面を、点と縁を結ぶ面に置き換える。
        while (pending.TryPop(out var start))
        {
            if (start.Removed)
                continue;
            var top = start.Outside.MaxBy(i => start.Height(at[i]));
            var seen = new List<Face> { start };
            var rim = new List<(int, int)>();
            start.Removed = true;
            for (var n = 0; n < seen.Count; n++)
                for (var k = 0; k < 3; k++)
                {
                    var (from, to) = (seen[n].Corners[k], seen[n].Corners[(k + 1) % 3]);
                    var next = edges[(to, from)];
                    if (next.Removed)
                        continue;
                    if (next.Height(at[top]) > 0)
                    {
                        next.Removed = true;
                        seen.Add(next);
                    }
                    else
                        rim.Add((from, to));
                }
            foreach (var face in seen)
                for (var k = 0; k < 3; k++)
                    edges.Remove((face.Corners[k], face.Corners[(k + 1) % 3]));
            Share(seen.SelectMany(f => f.Outside).Where(i => i != top), [.. rim.Select(e => Add(e.Item1, e.Item2, top))]);
        }

        var kept = new Dictionary<int, int>();
        var vertices = new List<Vector3D>();
        int[] source = [.. index.Values];
        int Vertex(int i)
        {
            if (!kept.TryGetValue(i, out var v))
            {
                kept.Add(i, v = vertices.Count);
                vertices.Add(points[source[i]]);
            }
            return v;
        }
        var triangles = faces.Where(f => !f.Removed).Select(f => (Vertex(f.Corners[0]), Vertex(f.Corners[1]), Vertex(f.Corners[2]))).ToArray();
        return new([.. vertices], triangles);
    }

    private static MeshFormatException NoVolume() => new(new("体積の無い形からは、凸包を作れません", "A convex hull needs a shape with volume"));
}
