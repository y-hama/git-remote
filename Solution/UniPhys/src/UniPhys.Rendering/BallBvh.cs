using UniPhys.Core;

namespace UniPhys.Rendering;

/// <summary>同じ大きさと色の球の集まりの BVH。球は自由に動き回るので、描くたびに作り直す。</summary>
public sealed class BallBvh
{
    private const int leafSize = 4;
    private readonly List<BvhNode> nodes = [];
    private readonly TriangleData[] items;

    private BallBvh(ReadOnlySpan<Vector3D> centers, double radius, Vector3D? color)
    {
        Color = color;
        Vector3D min = centers[0], max = min;
        foreach (var c in centers)
        {
            min = new(Math.Min(min.X, c.X), Math.Min(min.Y, c.Y), Math.Min(min.Z, c.Z));
            max = new(Math.Max(max.X, c.X), Math.Max(max.Y, c.Y), Math.Max(max.Z, c.Z));
        }
        Center = (min + max) * 0.5;
        Radius = (max - min).Length / 2 + radius;
        // 近い球が続くように、位置の2進数の桁を交互に並べた番号（モートン順序）で並べる。
        var longest = Math.Max(max.X - min.X, Math.Max(max.Y - min.Y, max.Z - min.Z));
        var scale = longest > 0 ? 1023 / longest : 0;
        var keys = new uint[centers.Length];
        items = new TriangleData[centers.Length];
        for (var i = 0; i < centers.Length; i++)
        {
            var p = (centers[i] - min) * scale;
            keys[i] = Spread((uint)p.X) | Spread((uint)p.Y) << 1 | Spread((uint)p.Z) << 2;
            items[i] = TriangleData.Ball(Float3.From((centers[i] - Center) * (1 / Radius)), (float)(radius / Radius));
        }
        Array.Sort(keys, items);
        Build(0, items.Length);
    }

    /// <summary>座標の原点と、1とする長さ。向きはワールド座標と同じ。</summary>
    public Vector3D Center { get; }
    public double Radius { get; }
    /// <summary>球の色。null なら物体の色。</summary>
    public Vector3D? Color { get; }
    public IReadOnlyList<BvhNode> Nodes => nodes;
    public IReadOnlyList<TriangleData> Items => items;

    /// <summary>球の種類ごとの BVH。</summary>
    public static IEnumerable<BallBvh> Of(Surface cloud)
    {
        var first = 0;
        foreach (var kind in cloud.Balls)
        {
            if (kind.Count > 0)
                yield return new(cloud.Vertices.AsSpan(first, kind.Count), kind.Radius, kind.Color);
            first += kind.Count;
        }
    }

    private void Build(int first, int count)
    {
        var index = nodes.Count;
        nodes.Add(default);
        BvhNode node;
        if (count <= leafSize)
        {
            node = new() { FirstTriangle = first, TriangleCount = count, Min = new(2f, 2f, 2f), Max = new(-2f, -2f, -2f) };
            for (var i = first; i < first + count; i++)
            {
                // FP32 への丸めで箱が球より小さくならないよう、少し広げる。
                var (c, r) = (items[i].A, items[i].E1.X + 1e-6f);
                (node.Min, node.Max) = Union(node.Min, node.Max, new(c.X - r, c.Y - r, c.Z - r), new(c.X + r, c.Y + r, c.Z + r));
            }
        }
        else
        {
            var left = nodes.Count;
            Build(first, count / 2);
            var right = nodes.Count;
            Build(first + count / 2, count - count / 2);
            (node.FirstTriangle, node.TriangleCount, node.Skip) = (0, 0, 0);
            (node.Min, node.Max) = Union(nodes[left].Min, nodes[left].Max, nodes[right].Min, nodes[right].Max);
        }
        node.Skip = nodes.Count;
        nodes[index] = node;
    }

    private static (Float3, Float3) Union(Float3 a, Float3 b, Float3 c, Float3 d) =>
        (new(Math.Min(a.X, c.X), Math.Min(a.Y, c.Y), Math.Min(a.Z, c.Z)), new(Math.Max(b.X, d.X), Math.Max(b.Y, d.Y), Math.Max(b.Z, d.Z)));

    /// <summary>10桁の2進数の、桁の間を2つずつ空ける。</summary>
    private static uint Spread(uint v)
    {
        v = (v | v << 16) & 0x030000FF;
        v = (v | v << 8) & 0x0300F00F;
        v = (v | v << 4) & 0x030C30C3;
        return (v | v << 2) & 0x09249249;
    }
}
