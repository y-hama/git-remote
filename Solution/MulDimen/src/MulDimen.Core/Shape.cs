namespace MulDimen.Core;

/// <summary>頂点と辺で表した図形。大きさは、すべての頂点が半径 1 の球に収まるようにそろえる。</summary>
/// <param name="Vertices">頂点ごとの、次元の数だけの座標。</param>
/// <param name="Edges">辺の両端の、頂点の番号。</param>
public sealed record Shape(string Kind, string Name, int Dimension, IReadOnlyList<double[]> Vertices, IReadOnlyList<(int A, int B)> Edges);

/// <summary>種類の名前と次元から、図形を作る。</summary>
public static class Shapes
{
    /// <summary>超立方体の頂点と辺は次元とともに倍々に増えるため、上限を置く（8次元で 256 個と 1024 本）。</summary>
    public const int MinDimension = 2, MaxDimension = 8;

    private static readonly Dictionary<string, Func<int, Shape>> Kinds = new() { ["hypercube"] = Hypercube };

    public static Shape Create(string kind, int dimension)
    {
        if (!Kinds.TryGetValue(kind, out var make))
            throw new ArgumentException($"図形の種類「{kind}」は無い");
        if (dimension is < MinDimension or > MaxDimension)
            throw new ArgumentException($"次元は {MinDimension} から {MaxDimension} まで（指定は {dimension}）");
        return make(dimension);
    }

    /// <summary>すべての座標が ±1/√n の点を頂点とし、1つの座標だけが違う2点を辺で結ぶ。</summary>
    private static Shape Hypercube(int n)
    {
        var half = 1 / Math.Sqrt(n);
        var vertices = Enumerable.Range(0, 1 << n)
            .Select(v => Enumerable.Range(0, n).Select(i => (v >> i & 1) == 0 ? -half : half).ToArray()).ToArray();
        var edges = from v in Enumerable.Range(0, 1 << n)
                    from i in Enumerable.Range(0, n)
                    where (v >> i & 1) == 0
                    select (v, v | 1 << i);
        return new("hypercube", $"{n}次元の超立方体", n, vertices, edges.ToArray());
    }
}
