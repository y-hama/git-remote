using Env3D.Core.Mathematics;
using Env3D.Core.Scene;

namespace Env3D.Physics.Deformable.Bodies;

/// <summary>四面体メッシュ。Tets は 4 つずつの頂点番号 (正の向き)、Surface は外向きの三角形 (3 つずつ)。</summary>
public sealed record TetMesh(Vec3d[] Nodes, int[] Tets, int[] Surface)
{
    public int TetCount => Tets.Length / 4;

    public static double SignedVolume(Vec3d a, Vec3d b, Vec3d c, Vec3d d) => Vec3d.Dot(b - a, Vec3d.Cross(c - a, d - a)) / 6;

    public double TetVolume(int t) => SignedVolume(Nodes[Tets[4 * t]], Nodes[Tets[4 * t + 1]], Nodes[Tets[4 * t + 2]], Nodes[Tets[4 * t + 3]]);

    public double Volume() { double v = 0; for (int t = 0; t < TetCount; t++) v += TetVolume(t); return v; }
}

/// <summary>
/// 解析形状の四面体分割 (設計 05 §2.1)。格子を置き、中心が形の中にある立方体を 5 つの四面体に分ける
/// (隣り合う立方体で分け方の向きを交互にして面をそろえる)。境界の頂点は形の表面へ射影し、反転する四面体が出たら射影を弱める。
/// </summary>
public static class TetMesher
{
    // 立方体の角の番号 b = x | y<<1 | z<<2。偶数の立方体は角 0,3,5,6 を切り落とし、中央に (1,2,4,7)。奇数はその逆
    private static readonly int[][] Even = [[0, 1, 2, 4], [3, 2, 1, 7], [5, 4, 1, 7], [6, 4, 2, 7], [1, 2, 4, 7]];
    private static readonly int[][] Odd = [[1, 0, 3, 5], [2, 3, 0, 6], [4, 5, 6, 0], [7, 6, 5, 3], [0, 3, 5, 6]];

    /// <param name="resolution">最も長い辺あたりの格子の数。</param>
    public static TetMesh Build(ShapeComponent s, int resolution)
    {
        if (!ShapeSdf.HasSdf(s) || s.Kind == "plane") throw new ArgumentException($"形 {s.Kind} は変形体にできません (球・箱・円柱・カプセル)");
        if (resolution < 1) throw new ArgumentOutOfRangeException(nameof(resolution));
        var half = HalfSize(s);
        double longest = 2 * Math.Max(half.X, Math.Max(half.Y, half.Z));
        double c = longest / resolution;
        int nx = Math.Max(1, (int)Math.Ceiling(2 * half.X / c - 1e-9)), ny = Math.Max(1, (int)Math.Ceiling(2 * half.Y / c - 1e-9)), nz = Math.Max(1, (int)Math.Ceiling(2 * half.Z / c - 1e-9));
        // 格子は形の中心にそろえる
        var origin = new Vec3d(-nx * c / 2, -ny * c / 2, -nz * c / 2);
        var nodeIndex = new Dictionary<(int, int, int), int>();
        var nodes = new List<Vec3d>();
        var tets = new List<int>();
        int Node(int i, int j, int k)
        {
            if (!nodeIndex.TryGetValue((i, j, k), out int id))
            {
                id = nodes.Count;
                nodeIndex[(i, j, k)] = id;
                nodes.Add(origin + new Vec3d(i * c, j * c, k * c));
            }
            return id;
        }
        for (int i = 0; i < nx; i++)
            for (int j = 0; j < ny; j++)
                for (int k = 0; k < nz; k++)
                {
                    var center = origin + new Vec3d((i + 0.5) * c, (j + 0.5) * c, (k + 0.5) * c);
                    if (ShapeSdf.Distance(s, center, out _) > 0) continue;
                    var corner = new int[8];
                    for (int b = 0; b < 8; b++) corner[b] = Node(i + (b & 1), j + ((b >> 1) & 1), k + ((b >> 2) & 1));
                    foreach (var t in ((i + j + k) & 1) == 0 ? Even : Odd)
                    {
                        int a = corner[t[0]], b1 = corner[t[1]], c1 = corner[t[2]], d = corner[t[3]];
                        if (TetMesh.SignedVolume(nodes[a], nodes[b1], nodes[c1], nodes[d]) < 0) (c1, d) = (d, c1);
                        tets.AddRange([a, b1, c1, d]);
                    }
                }
        if (tets.Count == 0) throw new ArgumentException("分割数が少なすぎて四面体ができません");
        var tetArr = tets.ToArray();
        var surface = SurfaceOf(tetArr);
        var nodeArr = nodes.ToArray();
        ProjectBoundary(s, nodeArr, tetArr, surface);
        return new TetMesh(nodeArr, tetArr, surface);
    }

    private static Vec3d HalfSize(ShapeComponent s) => s.Kind switch
    {
        "sphere" => new Vec3d(s.Radius, s.Radius, s.Radius),
        "box" => s.HalfExtents,
        "cylinder" => new Vec3d(s.Radius, s.HalfHeight, s.Radius),
        "capsule" => new Vec3d(s.Radius, s.HalfHeight + s.Radius, s.Radius),
        _ => throw new ArgumentException(s.Kind),
    };

    /// <summary>1 つの四面体にだけ属する面 = 表面 (外向き)。</summary>
    public static int[] SurfaceOf(int[] tets)
    {
        var count = new Dictionary<(int, int, int), (int A, int B, int C, int N)>();
        for (int t = 0; t < tets.Length; t += 4)
        {
            int a = tets[t], b = tets[t + 1], c = tets[t + 2], d = tets[t + 3];
            // 正の向きの四面体 (a,b,c,d) の外向きの面
            foreach (var (x, y, z) in new[] { (a, c, b), (a, b, d), (a, d, c), (b, c, d) })
            {
                var key = Sorted(x, y, z);
                count[key] = count.TryGetValue(key, out var e) ? (e.A, e.B, e.C, e.N + 1) : (x, y, z, 1);
            }
        }
        var list = new List<int>();
        foreach (var e in count.Values.Where(v => v.N == 1).OrderBy(v => Sorted(v.A, v.B, v.C)))
            list.AddRange([e.A, e.B, e.C]);
        return [.. list];
    }

    private static (int, int, int) Sorted(int a, int b, int c)
    {
        if (a > b) (a, b) = (b, a);
        if (b > c) (b, c) = (c, b);
        if (a > b) (a, b) = (b, a);
        return (a, b, c);
    }

    /// <summary>表面の頂点を形の表面へ射影する。反転した四面体があれば、その頂点の射影を半分ずつ戻す。</summary>
    private static void ProjectBoundary(ShapeComponent s, Vec3d[] nodes, int[] tets, int[] surface)
    {
        var boundary = surface.Distinct().Order().ToArray();
        var original = boundary.Select(i => nodes[i]).ToArray();
        var target = new Vec3d[boundary.Length];
        for (int k = 0; k < boundary.Length; k++)
        {
            var p = original[k];
            var q = p;
            for (int it = 0; it < 4; it++)   // 円柱・箱の角などで 1 回では表面に乗らないことがある
            {
                double d = ShapeSdf.Distance(s, q, out var n);
                q -= n * d;
            }
            target[k] = q;
        }
        var frac = Enumerable.Repeat(1.0, boundary.Length).ToArray();
        var slot = new Dictionary<int, int>();
        for (int k = 0; k < boundary.Length; k++) slot[boundary[k]] = k;
        for (int round = 0; round < 30; round++)
        {
            for (int k = 0; k < boundary.Length; k++) nodes[boundary[k]] = original[k] + (target[k] - original[k]) * frac[k];
            bool bad = false;
            for (int t = 0; t < tets.Length; t += 4)
            {
                double v = TetMesh.SignedVolume(nodes[tets[t]], nodes[tets[t + 1]], nodes[tets[t + 2]], nodes[tets[t + 3]]);
                if (v > 0) continue;
                bad = true;
                for (int m = 0; m < 4; m++) if (slot.TryGetValue(tets[t + m], out int sk)) frac[sk] *= 0.5;
            }
            if (!bad) return;
        }
        throw new InvalidOperationException("四面体の反転を直せません");
    }
}
