using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>変形する表面の BVH。三角形の分け方は初めの形で決め、その後は箱の大きさだけを直すので、毎回作り直すより速い。</summary>
public sealed class SurfaceBvh
{
    private readonly int[] sources;
    private readonly BvhNode[] nodes;
    private readonly TriangleData[] triangles;
    private Surface? current;

    public SurfaceBvh(Surface start)
    {
        Layout = start.Layout;
        var middle = Middle(start);
        var tree = new MeshBvh(new([.. start.Vertices.Select(v => v - middle)], Layout.Triangles));
        sources = [.. tree.Sources];
        nodes = [.. tree.Nodes];
        triangles = [.. tree.Triangles];
    }

    public SurfaceLayout Layout { get; }
    /// <summary>座標の原点と、1とする長さ。向きはワールド座標と同じ。</summary>
    public Vector3D Center { get; private set; }
    public double Radius { get; private set; }
    public IReadOnlyList<BvhNode> Nodes => nodes;
    public IReadOnlyList<TriangleData> Triangles => triangles;

    public void Update(Surface surface)
    {
        if (ReferenceEquals(surface, current))
            return;
        current = surface;
        Center = Middle(surface);
        Radius = surface.Vertices.Max(v => (v - Center).Length);
        var points = Array.ConvertAll(surface.Vertices, v => Float3.From((v - Center) * (1 / Radius)));
        var normals = Array.ConvertAll(surface.Normals(), Float3.From);
        for (var k = 0; k < triangles.Length; k++)
        {
            var (t, n) = (Layout.Triangles[sources[k]], Layout.Corners[sources[k]]);
            var a = points[t.A];
            triangles[k] = new() { A = a, E1 = points[t.B] - a, E2 = points[t.C] - a };
            if (n.A >= 0)
                (triangles[k].NormalA, triangles[k].NormalB, triangles[k].NormalC) = (normals[n.A], normals[n.B], normals[n.C]);
        }
        // 子は必ず親より後ろにあるので、後ろから順に箱を合わせる。
        for (var i = nodes.Length - 1; i >= 0; i--)
        {
            ref var node = ref nodes[i];
            if (node.TriangleCount == 0)
            {
                var (l, r) = (nodes[i + 1], nodes[nodes[i + 1].Skip]);
                (node.Min, node.Max) = (Least(l.Min, r.Min), Most(l.Max, r.Max));
                continue;
            }
            var (min, max) = (new Float3(float.MaxValue, float.MaxValue, float.MaxValue), new Float3(float.MinValue, float.MinValue, float.MinValue));
            for (var k = 0; k < node.TriangleCount; k++)
            {
                var t = triangles[node.FirstTriangle + k];
                var (b, c) = (t.A + t.E1, t.A + t.E2);
                (min, max) = (Least(min, Least(t.A, Least(b, c))), Most(max, Most(t.A, Most(b, c))));
            }
            // 丸めと平らな面で、箱が三角形より小さくならないよう少し広げる。
            var pad = new Float3(1e-6f, 1e-6f, 1e-6f);
            (node.Min, node.Max) = (min - pad, max + pad);
        }
    }

    private static Vector3D Middle(Surface s) => s.Vertices.Aggregate(Vector3D.Zero, (a, b) => a + b) * (1.0 / s.Vertices.Length);
    private static Float3 Least(Float3 a, Float3 b) => new(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y), Math.Min(a.Z, b.Z));
    private static Float3 Most(Float3 a, Float3 b) => new(Math.Max(a.X, b.X), Math.Max(a.Y, b.Y), Math.Max(a.Z, b.Z));
}
