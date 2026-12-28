namespace MulDimen.Core;

/// <summary>点ごとの値。色分けに使う（F-13）。</summary>
public sealed record PointValues(string Key, string Name, IReadOnlyList<double> Values);

/// <summary>図形ごとに用意した、模様の見やすい姿勢。1、2番目の軸の平面に、回転対称な模様が現れる。</summary>
/// <param name="Folds">何回対称に見えるか。</param>
public sealed record SymmetricPose(string Name, int Folds, double[,] Pose);

/// <summary>点と、点を結ぶ線で表した図形（F-12）。大きさは、すべての点が半径 1 の球に収まるようにそろえる。</summary>
/// <param name="Vertices">点ごとの、次元の数だけの座標。</param>
/// <param name="Edges">線の両端の、点の番号。Symmetric の平面で短く見えるものから並べる。</param>
/// <param name="EdgeSteps">線を間引く時の区切り。先頭からこの本数だけ残せば、模様の対称は崩れない。最後は全部の本数。</param>
/// <param name="EdgeLength">線1本の長さ。</param>
public sealed record Shape(string Kind, string Name, int Dimension, IReadOnlyList<double[]> Vertices, IReadOnlyList<(int A, int B)> Edges,
    IReadOnlyList<int> EdgeSteps, double EdgeLength, SymmetricPose Symmetric, IReadOnlyList<PointValues> Values)
{
    private readonly Lazy<ShadowAverage> shadow = new(() => Shadow.Average(Vertices, EdgeLength));

    /// <summary>あらゆる向きの、影の長さの平均。図形を回しても変わらないので、1度だけ求める。</summary>
    public ShadowAverage ShadowAverage => shadow.Value;

    /// <summary>割合（0〜1）に一番近い、模様の対称を崩さない線の数。</summary>
    public int EdgeCount(double share) => EdgeSteps.MinBy(n => Math.Abs(n - share * Edges.Count));

    /// <summary>
    /// 点と線に、対称に見える姿勢と、線の並び順、点の値を足して図形にする。
    /// </summary>
    /// <param name="turn">図形を自分自身に重ねる、長さを変えない変換。</param>
    /// <param name="order">turn を何回行うと元に戻るか。</param>
    public static Shape Build(string kind, string name, double[][] vertices, (int A, int B)[] edges, double[,] turn, int order, string valueName, double[] values)
    {
        var pose = Symmetry.Align(turn, order);
        var flat = vertices.Select(v => Rotation.Apply(pose, v)).ToArray();
        double Seen((int A, int B) e) => Math.Round(double.Hypot(flat[e.A][0] - flat[e.B][0], flat[e.A][1] - flat[e.B][1]), 6);
        // 変換は、平面の上の長さも変えない。同じ長さの線をまとめて残せば、対称が保たれる。
        var groups = edges.GroupBy(Seen).OrderBy(g => g.Key).Select(g => g.ToArray()).ToArray();
        var steps = new List<int> { 0 };
        foreach (var group in groups)
            steps.Add(steps[^1] + group.Length);
        var radii = flat.Select(p => Math.Round(double.Hypot(p[0], p[1]), 6)).ToArray();
        var rings = radii.Distinct().Order().ToList();
        var length = Math.Sqrt(vertices[edges[0].A].Zip(vertices[edges[0].B], (a, b) => (a - b) * (a - b)).Sum());
        return new(kind, name, vertices[0].Length, vertices, [.. groups.SelectMany(g => g)], steps, length,
            new($"{order}回対称に見える向き", order, pose),
            [new("ring", "輪の番号（内側から）", [.. radii.Select(r => rings.IndexOf(r) + 1.0)]), new("height", valueName, values)]);
    }
}

/// <summary>種類の名前と次元から、図形を作る。</summary>
public static class Shapes
{
    /// <summary>超立方体の頂点と辺は次元とともに倍々に増えるため、上限を置く（8次元で 256 個と 1024 本）。</summary>
    public const int MinDimension = 2, MaxDimension = 8;

    private sealed record Entry(int From, int To, Func<int, Shape> Make);

    /// <summary>ルート系は、図（点のつながり）だけで決まる。1本の枝に 0 から番号を振り、最後の点を枝の途中に付ける。</summary>
    private static readonly Dictionary<string, Entry> Kinds = new()
    {
        ["hypercube"] = new(MinDimension, MaxDimension, Hypercube),
        ["d4"] = new(4, 4, n => RootSystem.Create("d4", "正24胞体（D4 の 24 点）", n, 1)),
        ["e6"] = new(6, 6, n => RootSystem.Create("e6", "E6 の 72 点", n, 2)),
        ["e7"] = new(7, 7, n => RootSystem.Create("e7", "E7 の 126 点", n, 2)),
        ["e8"] = new(8, 8, n => RootSystem.Create("e8", "E8 の 240 点", n, 2)),
    };

    /// <summary>画面の一覧に出す図形。</summary>
    public static IReadOnlyList<(string Kind, int Dimension, string Name)> Catalog { get; } =
        [.. new[] { 3, 4, 5, 6 }.Select(n => ("hypercube", n, HypercubeName(n))), .. new[] { ("d4", 4), ("e6", 6), ("e7", 7), ("e8", 8) }.Select(k => (k.Item1, k.Item2, Create(k.Item1, k.Item2).Name))];

    /// <param name="dimension">次元が1つに決まっている図形では、省ける。</param>
    public static Shape Create(string kind, int? dimension = null)
    {
        if (!Kinds.TryGetValue(kind, out var entry))
            throw new ArgumentException($"図形の種類「{kind}」は無い");
        if (dimension is null && entry.From != entry.To)
            throw new ArgumentException($"図形「{kind}」には、次元の指定が要る");
        var n = dimension ?? entry.From;
        if (n < entry.From || n > entry.To)
            throw new ArgumentException($"図形「{kind}」の次元は {entry.From} から {entry.To} まで（指定は {n}）");
        return entry.Make(n);
    }

    private static string HypercubeName(int n) => n switch { 2 => "正方形", 3 => "立方体", _ => $"{n}次元の超立方体" };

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
        // 軸を1つずつずらし、最後の軸だけ向きを変えて最初へ戻す。2n 回で元に戻る。
        var turn = new double[n, n];
        for (var i = 1; i < n; i++)
            turn[i, i - 1] = 1;
        turn[0, n - 1] = -1;
        return Shape.Build("hypercube", HypercubeName(n), vertices, [.. edges], turn, 2 * n,
            "正の座標の数", [.. Enumerable.Range(0, 1 << n).Select(v => (double)System.Numerics.BitOperations.PopCount((uint)v))]);
    }
}
