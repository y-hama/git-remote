using UniPhys.Core;

namespace UniPhys.Physics;

/// <summary>物質の1つの点の、速度と変形。</summary>
/// <param name="Metric">変形していない時の長さを決める行列 G = AᵀA。今の配置での短い線 e の、変形していない時の長さの2乗は eᵀGe。</param>
public readonly record struct LocalMotion(Vector3D Velocity, Matrix Metric)
{
    /// <summary>相当塑性ひずみ。増えた所は、戻る先の形が変わっている。</summary>
    public double Plastic { get; init; }
}

/// <summary>
/// 物体の表面の点を、計算した速度の場に沿って動かす。描画のためのもので、計算の結果には影響しない。
/// </summary>
/// <remarks>
/// 格子の占める割合から表面を作ると、角が格子の幅ほど丸まり、格子を使い始めた時に見た目が跳ぶ。元の形の点を運べば、どちらも起きない。
/// 速度を足し続けるだけでは誤差が溜まり、長く回る物体の角がゆがむ。弾性体の形は変形の場で決まるので、
/// 物体の中にも点を置き、近い点どうしの距離が変形の場と合うように少しずつ直す。直す量は組の両側で等しく逆向きなので、全体の位置と向きは変えない。
/// </remarks>
public sealed class SurfaceMotion
{
    /// <summary>物体の中の点の間隔。格子の幅を1とする。</summary>
    private const double inner = 2;
    /// <summary>1回で直す、距離のずれの割合。</summary>
    private const double rate = 0.4;

    private readonly SurfaceLayout layout;
    private readonly int vertices;
    private readonly ContinuumUnits units;
    /// <summary>格子の幅を1とする位置と、弾性波の速さを1とする速度。初めの vertices 個が表面、残りは物体の中の点。</summary>
    private readonly Vector3D[] points, velocities;
    private readonly Matrix[] metrics;
    /// <summary>近い点の組と、変形していない時の距離。</summary>
    private readonly (int A, int B, double Length)[] pairs;
    private readonly int[] degree;
    /// <summary>点ごとの、前に調べた時の相当塑性ひずみ。</summary>
    private readonly double[] plastic;
    private double seen;

    /// <param name="start">時刻0の表面。</param>
    /// <param name="body">時刻0の物体。</param>
    /// <param name="shift">時刻0からの移動。</param>
    /// <param name="now">格子の単位で表した時刻。</param>
    public SurfaceMotion(Surface start, ContinuumBody body, Vector3D shift, ContinuumUnits units, double now)
    {
        (layout, vertices, this.units, seen) = (start.Layout, start.Vertices.Length, units, now);
        var step = inner * units.Length;
        var filled = new Dictionary<(int, int, int), int>();
        var all = start.Vertices.ToList();
        (int X, int Y, int Z) Cell(Vector3D p) => ((int)Math.Floor((p.X - body.Min.X) / step), (int)Math.Floor((p.Y - body.Min.Y) / step), (int)Math.Floor((p.Z - body.Min.Z) / step));
        var (nx, ny, nz) = Cell(body.Max);
        for (var z = 0; z <= nz; z++)
        for (var y = 0; y <= ny; y++)
        for (var x = 0; x <= nx; x++)
        {
            var p = body.Min + new Vector3D(x + 0.5, y + 0.5, z + 0.5) * step;
            if (!body.Contains(p))
                continue;
            filled.Add((x, y, z), all.Count);
            all.Add(p);
        }
        var links = new HashSet<(int, int)>();
        void Link(int a, int b) => links.Add(a < b ? (a, b) : (b, a));
        foreach (var (a, b, c) in layout.Triangles)
        {
            Link(a, b);
            Link(b, c);
            Link(c, a);
        }
        for (var i = 0; i < all.Count; i++)
        {
            var (x, y, z) = Cell(all[i]);
            for (var k = 0; k < 27; k++)
                if (filled.TryGetValue((x + k % 3 - 1, y + k / 3 % 3 - 1, z + k / 9 - 1), out var j) && j != i)
                    Link(i, j);
        }
        pairs = [.. links.Order().Select(l => (l.Item1, l.Item2, (all[l.Item1] - all[l.Item2]).Length / units.Length)).Where(l => l.Item3 > 0)];
        degree = new int[all.Count];
        foreach (var (a, b, _) in pairs)
        {
            degree[a]++;
            degree[b]++;
        }
        points = [.. all.Select(p => (p + shift) * (1 / units.Length))];
        velocities = [.. all.Select(p => body.Velocity(p) * (1 / units.Speed))];
        metrics = new Matrix[points.Length];
        plastic = new double[points.Length];
    }

    /// <summary>now まで進める。前の時刻と今の速度の平均で動かす。</summary>
    /// <param name="at">点の位置から、今の速度と変形を返す。位置と速度は格子の単位。求められなければ null で、前の速度を使う。</param>
    public void Advance(Func<Vector3D, LocalMotion?> at, double now)
    {
        var dt = now - seen;
        seen = now;
        // 点ごとに独立しているので、並べて計算しても結果は変わらない。
        var yielded = new bool[points.Length];
        Parallel.For(0, points.Length, i =>
        {
            var local = at(points[i] + velocities[i] * dt);
            var v = local?.Velocity ?? velocities[i];
            points[i] += (velocities[i] + v) * (dt / 2);
            velocities[i] = v;
            metrics[i] = local?.Metric ?? new(1, 1, 1, 0, 0, 0);
            if (local?.Plastic > plastic[i] + 1e-5)
                (plastic[i], yielded[i]) = (local.Value.Plastic, true);
        });
        var moves = new Vector3D[points.Length];
        for (var k = 0; k < pairs.Length; k++)
        {
            var (a, b, length) = pairs[k];
            var e = points[b] - points[a];
            var original = Math.Sqrt(Vector3D.Dot(e, (metrics[a] + metrics[b]) * 0.5 * e));
            if (!(original > 0))
                continue;
            // 降伏した所は、今の形から弾性の分を除いた長さが、新しい戻る先になる。
            if (yielded[a] || yielded[b])
            {
                pairs[k].Length = original;
                continue;
            }
            // 両側の点の組の数に応じて分ける。多くの組を持つ点が動きすぎないようにするため。
            var move = e * ((1 - length / original) * rate / Math.Max(degree[a], degree[b]) * 2);
            moves[a] += move;
            moves[b] -= move;
        }
        for (var i = 0; i < points.Length; i++)
            points[i] += moves[i];
    }

    /// <summary>now の表面。進めた後の短い間は、最後の速度で動くとみなす。</summary>
    public Surface At(double now)
    {
        var result = new Vector3D[vertices];
        for (var i = 0; i < vertices; i++)
            result[i] = (points[i] + velocities[i] * (now - seen)) * units.Length;
        return new(layout, result);
    }
}
