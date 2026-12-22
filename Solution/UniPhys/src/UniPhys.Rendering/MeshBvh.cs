using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>原点を中心とする半径1の球に収まるよう縮めたメッシュと BVH。</summary>
public sealed class MeshBvh
{
    private const int LeafSize = 4;
    /// <summary>分ける場所の候補を、軸ごとに幾つに区切って探すか。</summary>
    private const int Bins = 12;
    private readonly List<BvhNode> nodes = [];
    private readonly List<TriangleData> triangles = [];
    private readonly List<int> sources = [];
    private readonly Mesh mesh;

    public MeshBvh(Mesh mesh)
    {
        this.mesh = mesh;
        Radius = mesh.Vertices.Max(v => v.Length);
        var centers = mesh.Triangles.Select(t => (mesh.Vertices[t.A] + mesh.Vertices[t.B] + mesh.Vertices[t.C]) * (1.0 / 3)).ToArray();
        var bounds = mesh.Triangles.Select(t => Box.Empty.With(mesh.Vertices[t.A]).With(mesh.Vertices[t.B]).With(mesh.Vertices[t.C])).ToArray();
        Build(Enumerable.Range(0, centers.Length).ToArray(), centers, bounds);
    }

    public Mesh Mesh => mesh;
    public double Radius { get; }
    public IReadOnlyList<BvhNode> Nodes => nodes;
    public IReadOnlyList<TriangleData> Triangles => triangles;
    /// <summary>Triangles の順に並べた、元のメッシュでの三角形の番号。</summary>
    public IReadOnlyList<int> Sources => sources;

    /// <param name="bounds">三角形ごとの、囲む箱。</param>
    private void Build(Span<int> items, Vector3D[] centers, Box[] bounds)
    {
        var (all, middle) = (Box.Empty, Box.Empty);
        foreach (var i in items)
        {
            all = all.With(bounds[i]);
            middle = middle.With(centers[i]);
        }
        // FP32 への丸めと平らな面で箱が三角形より小さくならないよう、少し広げる。
        const double pad = 1e-6;
        var margin = Vector3D.One * pad;
        var index = nodes.Count;
        var node = new BvhNode { Min = Float3.From(all.Min * (1 / Radius) - margin), Max = Float3.From(all.Max * (1 / Radius) + margin) };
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
            var left = Split(items, centers, bounds, middle);
            Build(items[..left], centers, bounds);
            Build(items[left..], centers, bounds);
        }
        node.Skip = nodes.Count;
        nodes[index] = node;
    }

    /// <summary>三角形を2つの組に分けて並べ替え、前の組の数を返す。光線が調べる三角形の数の見込み（箱の表面積×三角形の数）が最も小さくなる所で分ける。</summary>
    private static int Split(Span<int> items, Vector3D[] centers, Box[] bounds, Box middle)
    {
        Span<Box> boxes = stackalloc Box[Bins];
        Span<int> counts = stackalloc int[Bins];
        Span<double> costs = stackalloc double[Bins];
        var (best, bestAxis, bestBin) = (double.MaxValue, -1, 0);
        for (var axis = 0; axis < 3; axis++)
        {
            var (low, size) = (Along(middle.Min, axis), Along(middle.Max - middle.Min, axis));
            if (!(size > 0))
                continue;
            boxes.Fill(Box.Empty);
            counts.Clear();
            foreach (var i in items)
            {
                var bin = Bin(Along(centers[i], axis), low, size);
                boxes[bin] = boxes[bin].With(bounds[i]);
                counts[bin]++;
            }
            var (box, count) = (Box.Empty, 0);
            for (var b = 0; b < Bins - 1; b++)
            {
                (box, count) = (box.With(boxes[b]), count + counts[b]);
                costs[b] = count == 0 ? double.MaxValue : box.Area * count;
            }
            (box, count) = (Box.Empty, 0);
            for (var b = Bins - 1; b > 0; b--)
            {
                (box, count) = (box.With(boxes[b]), count + counts[b]);
                if (count > 0 && costs[b - 1] < double.MaxValue && costs[b - 1] + box.Area * count < best)
                    (best, bestAxis, bestBin) = (costs[b - 1] + box.Area * count, axis, b);
            }
        }
        // すべての中心が重なっている時は、どう分けても同じなので、数で半分にする。
        if (bestAxis < 0)
            return items.Length / 2;
        var (start, extent, left) = (Along(middle.Min, bestAxis), Along(middle.Max - middle.Min, bestAxis), 0);
        for (var k = 0; k < items.Length; k++)
            if (Bin(Along(centers[items[k]], bestAxis), start, extent) < bestBin)
            {
                (items[left], items[k]) = (items[k], items[left]);
                left++;
            }
        return left;
    }

    private static int Bin(double value, double low, double size) => Math.Min(Bins - 1, (int)((value - low) / size * Bins));

    private static double Along(Vector3D v, int axis) => axis == 0 ? v.X : axis == 1 ? v.Y : v.Z;

    /// <summary>軸に沿った箱。</summary>
    private readonly record struct Box(Vector3D Min, Vector3D Max)
    {
        public static Box Empty { get; } = new(new(double.MaxValue, double.MaxValue, double.MaxValue), new(double.MinValue, double.MinValue, double.MinValue));
        public double Area => Max - Min is var e ? e.X * e.Y + e.Y * e.Z + e.Z * e.X : 0;
        public Box With(Vector3D p) => new(
            new(Math.Min(Min.X, p.X), Math.Min(Min.Y, p.Y), Math.Min(Min.Z, p.Z)),
            new(Math.Max(Max.X, p.X), Math.Max(Max.Y, p.Y), Math.Max(Max.Z, p.Z)));
        public Box With(Box b) => new(
            new(Math.Min(Min.X, b.Min.X), Math.Min(Min.Y, b.Min.Y), Math.Min(Min.Z, b.Min.Z)),
            new(Math.Max(Max.X, b.Max.X), Math.Max(Max.Y, b.Max.Y), Math.Max(Max.Z, b.Max.Z)));
    }
}
