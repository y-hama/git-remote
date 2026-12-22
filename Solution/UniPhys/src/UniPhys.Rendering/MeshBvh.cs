using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>原点を中心とする半径1の球に収まるよう縮めたメッシュと BVH。</summary>
public sealed class MeshBvh
{
    private const int LeafSize = 4;
    private readonly List<BvhNode> nodes = [];
    private readonly List<TriangleData> triangles = [];
    private readonly List<int> sources = [];
    private readonly Mesh mesh;

    public MeshBvh(Mesh mesh)
    {
        this.mesh = mesh;
        Radius = mesh.Vertices.Max(v => v.Length);
        var centers = mesh.Triangles.Select(t => (mesh.Vertices[t.A] + mesh.Vertices[t.B] + mesh.Vertices[t.C]) * (1.0 / 3)).ToArray();
        Build(Enumerable.Range(0, centers.Length).ToArray(), centers);
    }

    public Mesh Mesh => mesh;
    public double Radius { get; }
    public IReadOnlyList<BvhNode> Nodes => nodes;
    public IReadOnlyList<TriangleData> Triangles => triangles;
    /// <summary>Triangles の順に並べた、元のメッシュでの三角形の番号。</summary>
    public IReadOnlyList<int> Sources => sources;

    private void Build(Span<int> items, Vector3D[] centers)
    {
        Vector3D min = new(double.MaxValue, double.MaxValue, double.MaxValue), max = -min, cmin = min, cmax = max;
        foreach (var i in items)
        {
            var t = mesh.Triangles[i];
            foreach (var v in (ReadOnlySpan<int>)[t.A, t.B, t.C])
                (min, max) = Extend(min, max, mesh.Vertices[v]);
            (cmin, cmax) = Extend(cmin, cmax, centers[i]);
        }
        // FP32 への丸めと平らな面で箱が三角形より小さくならないよう、少し広げる。
        const double pad = 1e-6;
        var margin = Vector3D.One * pad;
        var index = nodes.Count;
        var node = new BvhNode { Min = Float3.From(min * (1 / Radius) - margin), Max = Float3.From(max * (1 / Radius) + margin) };
        nodes.Add(node);
        if (items.Length <= LeafSize)
        {
            node.FirstTriangle = triangles.Count;
            node.TriangleCount = items.Length;
            foreach (var i in items)
            {
                sources.Add(i);
                var t = mesh.Triangles[i];
                var a = mesh.Vertices[t.A] * (1 / Radius);
                triangles.Add(new() { A = Float3.From(a), E1 = Float3.From(mesh.Vertices[t.B] * (1 / Radius) - a), E2 = Float3.From(mesh.Vertices[t.C] * (1 / Radius) - a) });
            }
        }
        else
        {
            var e = cmax - cmin;
            Func<int, double> key = e.X >= e.Y && e.X >= e.Z ? i => centers[i].X : e.Y >= e.Z ? i => centers[i].Y : i => centers[i].Z;
            items.Sort((a, b) => key(a).CompareTo(key(b)));
            Build(items[..(items.Length / 2)], centers);
            Build(items[(items.Length / 2)..], centers);
        }
        node.Skip = nodes.Count;
        nodes[index] = node;
    }

    private static (Vector3D, Vector3D) Extend(Vector3D min, Vector3D max, Vector3D p) => (
        new(Math.Min(min.X, p.X), Math.Min(min.Y, p.Y), Math.Min(min.Z, p.Z)),
        new(Math.Max(max.X, p.X), Math.Max(max.Y, p.Y), Math.Max(max.Z, p.Z)));
}
