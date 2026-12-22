using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>シーンの物体の表面を、変形を表せる細かさの三角形で覆う。形は BodyShape と同じ。</summary>
public static class BodySurface
{
    /// <summary>1周、または1辺を分ける数の範囲。粗い格子でも丸く見え、細かい格子でも描画が重くならないようにする。</summary>
    private const int minRound = 64, maxRound = 160, maxSide = 40;

    /// <param name="meshes">メッシュのファイル名から、読み込み済みのメッシュを返す。</param>
    /// <param name="spacing">三角形の辺の長さの目安。格子の幅とする。</param>
    public static Surface Of(SceneObject node, Pose world, Func<string, Mesh?> meshes, double spacing)
    {
        var shape = node.Trait(TraitKeys.Shape)!;
        var s = node.Scale;
        Vector3D Place(Vector3D p) => world.Transform(new(p.X * s.X, p.Y * s.Y, p.Z * s.Z));
        var kind = shape.Text("kind");
        if (kind == "mesh")
        {
            var mesh = meshes(shape.Text("file"))!;
            var parts = Split([.. mesh.Vertices.Select(Place)], mesh.Triangles, spacing);
            return new(new(parts.Triangles, [.. parts.Triangles.Select(_ => (-1, -1, -1))], 0), parts.Vertices);
        }

        var b = new Builder(kind switch
        {
            "box" => shape.Vector("size").Length,
            "torus" => shape.Real("majorRadius"),
            _ => shape.Real("radius"),
        });
        int Round(double radius) => Math.Clamp((int)Math.Ceiling(2 * Math.PI * radius / spacing), minRound, maxRound);
        int Side(double length) => Math.Clamp((int)Math.Ceiling(length / spacing), 1, maxSide);
        switch (kind)
        {
            case "sphere":
            {
                var r = shape.Real("radius");
                var n = Round(r * Math.Max(s.X, Math.Max(s.Y, s.Z))) / 4;
                // 立方体の面を球にふくらませる。極に細い三角形が集まらない。
                for (var f = 0; f < 6; f++)
                    b.Patch(n, n, (u, v) => Face(f, Math.Tan((2 * u - 1) * Math.PI / 4), Math.Tan((2 * v - 1) * Math.PI / 4)).Normalized() * r, _ => Vector3D.Zero, smooth: true);
                break;
            }
            case "box":
            {
                var half = shape.Vector("size") * 0.5;
                int[] sides = [Side(2 * half.X * s.X), Side(2 * half.Y * s.Y), Side(2 * half.Z * s.Z)];
                for (var f = 0; f < 6; f++)
                    b.Patch(sides[(f / 2 + 1) % 3], sides[(f / 2 + 2) % 3], (u, v) => Face(f, 2 * u - 1, 2 * v - 1) is var p ? new(p.X * half.X, p.Y * half.Y, p.Z * half.Z) : default, _ => Vector3D.Zero);
                break;
            }
            case "cylinder" or "cone":
            {
                var (r, half) = (shape.Real("radius"), shape.Real("height") / 2);
                var cone = kind == "cone";
                var around = Round(r * Math.Max(s.X, s.Y));
                var rings = Side(r * Math.Max(s.X, s.Y));
                Vector3D At(double u, double radius, double z) => new(radius * Math.Cos(2 * Math.PI * u), radius * Math.Sin(2 * Math.PI * u), z);
                var inner = new Vector3D(0, 0, cone ? -half / 2 : 0);
                b.Patch(around, Side(2 * half * s.Z), (u, v) => At(u, cone ? r * (1 - v) : r, (2 * v - 1) * half), _ => inner, loopU: true);
                b.Patch(around, rings, (u, v) => At(u, r * v, -half), _ => inner, loopU: true);
                if (!cone)
                    b.Patch(around, rings, (u, v) => At(u, r * v, half), _ => inner, loopU: true);
                break;
            }
            case "torus":
            {
                var (major, minor) = (shape.Real("majorRadius"), shape.Real("minorRadius"));
                var wide = Math.Max(s.X, s.Y);
                b.Patch(Round((major + minor) * wide), Math.Max(minRound / 2, Round(minor * Math.Max(wide, s.Z)) / 2), (u, v) =>
                {
                    var ring = major + minor * Math.Cos(2 * Math.PI * v);
                    return new(ring * Math.Cos(2 * Math.PI * u), ring * Math.Sin(2 * Math.PI * u), minor * Math.Sin(2 * Math.PI * v));
                }, p => new Vector3D(p.X, p.Y, 0).Normalized() * major, loopU: true, loopV: true);
                break;
            }
            default:
                throw new ArgumentException($"未知の形状: {kind}");
        }
        return b.Build(Place);
    }

    /// <summary>1辺2の立方体の、f 番目の面の点。</summary>
    private static Vector3D Face(int f, double u, double v)
    {
        var w = f % 2 == 0 ? 1.0 : -1.0;
        return (f / 2) switch { 0 => new(w, u, v), 1 => new(v, w, u), _ => new(u, v, w) };
    }

    /// <param name="size">物体の大きさの目安。</param>
    private sealed class Builder(double size)
    {
        private readonly Dictionary<(long, long, long), int> index = [];
        private readonly List<Vector3D> vertices = [];
        private readonly List<(int, int, int)> triangles = [], corners = [];
        private int normals;

        /// <summary>0〜1 の u、v で表される面を、縦横に分けて加える。</summary>
        /// <param name="inside">点に近い、物体の内側の点。三角形の向きを決めるのに使う。</param>
        /// <param name="smooth">他の面とも滑らかにつながる。</param>
        /// <param name="loopU">u の端どうしがつながる。</param>
        public void Patch(int nu, int nv, Func<double, double, Vector3D> at, Func<Vector3D, Vector3D> inside, bool smooth = false, bool loopU = false, bool loopV = false)
        {
            var first = normals;
            (int Vertex, int Normal) Corner(int i, int j)
            {
                if (loopU) i %= nu;
                if (loopV) j %= nv;
                var vertex = Vertex(at((double)i / nu, (double)j / nv));
                return (vertex, smooth ? vertex : first + j * (nu + 1) + i);
            }
            for (var j = 0; j < nv; j++)
            for (var i = 0; i < nu; i++)
            {
                var (a, b, c, d) = (Corner(i, j), Corner(i + 1, j), Corner(i + 1, j + 1), Corner(i, j + 1));
                Add(a, b, c, inside);
                Add(a, c, d, inside);
            }
            normals = smooth ? Math.Max(normals, vertices.Count) : first + (nu + 1) * (nv + 1);
        }

        /// <summary>隣の面と共有する点は、丸め誤差があっても1つにまとめる。</summary>
        private int Vertex(Vector3D p)
        {
            var unit = 1e-7 * size;
            var key = ((long)Math.Round(p.X / unit), (long)Math.Round(p.Y / unit), (long)Math.Round(p.Z / unit));
            if (index.TryGetValue(key, out var i))
                return i;
            index.Add(key, vertices.Count);
            vertices.Add(p);
            return vertices.Count - 1;
        }

        private void Add((int Vertex, int Normal) a, (int Vertex, int Normal) b, (int Vertex, int Normal) c, Func<Vector3D, Vector3D> inside)
        {
            // 円の中心や円錐の頂点で、つぶれた三角形は加えない。
            if (a.Vertex == b.Vertex || b.Vertex == c.Vertex || c.Vertex == a.Vertex)
                return;
            var (pa, pb, pc) = (vertices[a.Vertex], vertices[b.Vertex], vertices[c.Vertex]);
            var middle = (pa + pb + pc) * (1.0 / 3);
            if (Vector3D.Dot(Vector3D.Cross(pb - pa, pc - pa), middle - inside(middle)) < 0)
                (b, c) = (c, b);
            triangles.Add((a.Vertex, b.Vertex, c.Vertex));
            corners.Add((a.Normal, b.Normal, c.Normal));
        }

        public Surface Build(Func<Vector3D, Vector3D> place) => new(new([.. triangles], [.. corners], normals), [.. vertices.Select(place)]);
    }

    /// <summary>spacing より長い辺を半分に分ける。辺を共有する三角形は同じ点で分かれるので、すき間はできない。</summary>
    private static (Vector3D[] Vertices, (int A, int B, int C)[] Triangles) Split(Vector3D[] start, (int A, int B, int C)[] triangles, double spacing)
    {
        const int limit = 40_000;
        var vertices = start.ToList();
        var now = triangles.ToList();
        while (now.Count < limit)
        {
            var middles = new Dictionary<(int, int), int>();
            int? Middle(int a, int b)
            {
                if ((vertices[a] - vertices[b]).Length <= spacing)
                    return null;
                var key = a < b ? (a, b) : (b, a);
                if (!middles.TryGetValue(key, out var m))
                {
                    middles.Add(key, m = vertices.Count);
                    vertices.Add((vertices[a] + vertices[b]) * 0.5);
                }
                return m;
            }
            var next = new List<(int, int, int)>();
            foreach (var t in now)
            {
                var (a, b, c) = t;
                var (ab, bc, ca) = (Middle(a, b), Middle(b, c), Middle(c, a));
                // 分ける辺が ab から始まるように回し、場合の数を減らす。
                for (var k = 0; k < 2 && (ab is null || ca is not null && bc is null); k++)
                    ((a, b, c), (ab, bc, ca)) = ((b, c, a), (bc, ca, ab));
                if (ab is not { } p)
                    next.Add((a, b, c));
                else if (bc is not { } q)
                    next.AddRange([(a, p, c), (p, b, c)]);
                else if (ca is not { } r)
                    next.AddRange([(p, b, q), (a, p, q), (a, q, c)]);
                else
                    next.AddRange([(a, p, r), (p, b, q), (r, q, c), (p, q, r)]);
            }
            now = next;
            if (middles.Count == 0)
                break;
        }
        return ([.. vertices], [.. now]);
    }
}
