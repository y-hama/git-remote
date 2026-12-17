using Env3D.Core.Mathematics;
using Env3D.Geometry.Mesh;
using Env3D.Geometry.Shapes;

namespace Env3D.Geometry.Bvh;

/// <summary>メッシュ BVH の節。Count &gt; 0 なら葉で、Tris[First..First+Count) の三角形を持つ。内部節の子は First と First+1 ではなく Left/Right。</summary>
public struct MeshBvhNode
{
    public Aabb Box;
    public int Left, Right, First, Count;
}

/// <summary>
/// 三角形メッシュの BVH (下位、BLAS。設計 04 §5)。CPU で表面積ヒューリスティック (SAH、12 区間) により作る。
/// 入力だけで決まる (決定的)。交差は「最も近い t、同じなら三角形の番号の小さい方」で、総当たりと同じ結果になる。
/// </summary>
public sealed class MeshBvh
{
    private const int Bins = 12;
    private const int MaxLeaf = 4;
    public MeshBvhNode[] Nodes { get; }
    /// <summary>葉が指す三角形の番号 (並べ替え済み)。</summary>
    public int[] Tris { get; }

    private MeshBvh(MeshBvhNode[] nodes, int[] tris)
    {
        Nodes = nodes;
        Tris = tris;
    }

    public static MeshBvh Build(MeshAsset mesh)
    {
        int n = mesh.TriangleCount;
        var v = mesh.Vertices; var idx = mesh.Indices;
        var boxes = new Aabb[n];
        var cents = new Vec3d[n];
        for (int i = 0; i < n; i++)
        {
            var b = Aabb.Empty.Union(v[idx[3 * i]]).Union(v[idx[3 * i + 1]]).Union(v[idx[3 * i + 2]]);
            boxes[i] = b;
            cents[i] = b.Center;
        }
        var tris = Enumerable.Range(0, n).ToArray();
        var nodes = new List<MeshBvhNode>(Math.Max(1, 2 * n / MaxLeaf));
        if (n == 0)
        {
            nodes.Add(new MeshBvhNode { Box = Aabb.Empty, First = 0, Count = 0, Left = -1, Right = -1 });
            return new MeshBvh([.. nodes], tris);
        }
        BuildNode(0, n);
        return new MeshBvh([.. nodes], tris);

        int BuildNode(int first, int count)
        {
            var box = Aabb.Empty; var cb = Aabb.Empty;
            for (int i = first; i < first + count; i++) { box = box.Union(boxes[tris[i]]); cb = cb.Union(cents[tris[i]]); }
            int self = nodes.Count;
            nodes.Add(new MeshBvhNode { Box = box, First = first, Count = count, Left = -1, Right = -1 });
            if (count <= MaxLeaf) return self;
            // 最も長い軸から順に SAH の最小を探す
            double bestCost = double.PositiveInfinity; int bestAxis = -1, bestSplit = -1;
            for (int axis = 0; axis < 3; axis++)
            {
                double lo = Comp(cb.Min, axis), hi = Comp(cb.Max, axis);
                if (!(hi > lo)) continue;
                var binBox = new Aabb[Bins]; var binCount = new int[Bins];
                for (int b = 0; b < Bins; b++) binBox[b] = Aabb.Empty;
                double scale = Bins / (hi - lo);
                for (int i = first; i < first + count; i++)
                {
                    int b = Bin(Comp(cents[tris[i]], axis), lo, scale);
                    binCount[b]++; binBox[b] = binBox[b].Union(boxes[tris[i]]);
                }
                for (int s = 1; s < Bins; s++)
                {
                    var lb = Aabb.Empty; var rb = Aabb.Empty; int lc = 0, rc = 0;
                    for (int b = 0; b < s; b++) { lb = lb.Union(binBox[b]); lc += binCount[b]; }
                    for (int b = s; b < Bins; b++) { rb = rb.Union(binBox[b]); rc += binCount[b]; }
                    if (lc == 0 || rc == 0) continue;
                    double cost = lc * Area(lb) + rc * Area(rb);
                    if (cost < bestCost) { bestCost = cost; bestAxis = axis; bestSplit = s; }
                }
            }
            int mid;
            if (bestAxis < 0)
            {
                // 重心がすべて同じ: 番号の順に半分に分ける
                mid = first + count / 2;
            }
            else
            {
                double lo = Comp(cb.Min, bestAxis), scale = Bins / (Comp(cb.Max, bestAxis) - lo);
                // 安定な分割 (左右それぞれ元の順を保つ) で決定的にする
                var left = new List<int>(); var right = new List<int>();
                for (int i = first; i < first + count; i++)
                    (Bin(Comp(cents[tris[i]], bestAxis), lo, scale) < bestSplit ? left : right).Add(tris[i]);
                left.CopyTo(tris, first);
                right.CopyTo(tris, first + left.Count);
                mid = first + left.Count;
            }
            int l = BuildNode(first, mid - first);
            int r = BuildNode(mid, first + count - mid);
            var node = nodes[self];
            node.Left = l; node.Right = r; node.Count = 0;
            nodes[self] = node;
            return self;
        }
    }

    private static int Bin(double c, double lo, double scale) => Math.Clamp((int)((c - lo) * scale), 0, Bins - 1);
    private static double Comp(Vec3d v, int a) => a == 0 ? v.X : a == 1 ? v.Y : v.Z;
    private static double Area(Aabb b) { var s = b.Size; return s.X * s.Y + s.Y * s.Z + s.Z * s.X; }

    /// <summary>最も近い三角形 (tMin &lt; t &lt; tMax)。同じ t なら番号の小さい方。</summary>
    public bool Intersect(MeshAsset mesh, in Ray ray, double tMin, double tMax, out double bestT, out int bestTri)
    {
        bestT = tMax; bestTri = -1;
        var v = mesh.Vertices; var idx = mesh.Indices;
        var inv = new Vec3d(1 / ray.Direction.X, 1 / ray.Direction.Y, 1 / ray.Direction.Z);
        Span<int> stack = stackalloc int[64];
        int sp = 0;
        stack[sp++] = 0;
        while (sp > 0)
        {
            ref readonly var nd = ref Nodes[stack[--sp]];
            if (!BoxHit(nd.Box, ray.Origin, inv, bestT)) continue;
            if (nd.Count > 0)
            {
                for (int k = nd.First; k < nd.First + nd.Count; k++)
                {
                    int tri = Tris[k];
                    if (TriangleMeshShape.IntersectTriangle(ray, v[idx[3 * tri]], v[idx[3 * tri + 1]], v[idx[3 * tri + 2]], out double t)
                        && t > tMin && (t < bestT || (t == bestT && bestTri >= 0 && tri < bestTri)))
                    {
                        bestT = t; bestTri = tri;
                    }
                }
                continue;
            }
            stack[sp++] = nd.Left;
            stack[sp++] = nd.Right;
        }
        return bestTri >= 0;
    }

    /// <summary>箱と光線 (0 ≤ t ≤ tMax、端を含む: 同じ t の候補を落とさない)。</summary>
    public static bool BoxHit(in Aabb b, Vec3d o, Vec3d inv, double tMax)
    {
        double t0 = 0, t1 = tMax;
        for (int a = 0; a < 3; a++)
        {
            double lo = Comp(b.Min, a), hi = Comp(b.Max, a), oo = Comp(o, a), iv = Comp(inv, a);
            double x = (lo - oo) * iv, y = (hi - oo) * iv;
            if (double.IsNaN(x) || double.IsNaN(y)) continue;
            if (x > y) (x, y) = (y, x);
            if (x > t0) t0 = x;
            if (y < t1) t1 = y;
            if (t0 > t1) return false;
        }
        return true;
    }
}
