using System.Numerics;
using Env3D.Core.Mathematics;

namespace Env3D.Geometry.Bvh;

/// <summary>
/// LBVH の節 (設計 04 §5)。内部節は 0..n-2、葉は n-1..2n-2 (葉 i は並べ替え後 i 番目の要素)。
/// Left / Right は同じ通し番号。根は 0 (要素が 1 個なら葉 0 = 通し番号 0)。
/// </summary>
public struct LbvhNode
{
    public double MinX, MinY, MinZ, MaxX, MaxY, MaxZ;
    public int Left, Right, Parent;

    public readonly Aabb Box => new(new Vec3d(MinX, MinY, MinZ), new Vec3d(MaxX, MaxY, MaxZ));
}

/// <summary>
/// 線形 BVH (Karras 2012)。物体の境界箱 (TLAS) や粒子の BVH に使う。
/// 重心のモートン符号 (各軸 10 ビット) で安定に並べ替える (同じ符号は元の番号順) ので、結果は入力だけで決まる (決定的)。
/// 内部節は各節が独立に作れるので GPU でも同じ木になる (GpuLbvh)。
/// </summary>
public sealed class Lbvh
{
    public LbvhNode[] Nodes { get; }
    /// <summary>葉 i が指す元の要素の番号。</summary>
    public int[] Order { get; }
    public int Count => Order.Length;

    public Lbvh(LbvhNode[] nodes, int[] order)
    {
        Nodes = nodes;
        Order = order;
    }

    public bool IsLeaf(int node) => node >= Count - 1;
    public int LeafItem(int node) => Order[node - (Count - 1)];

    /// <summary>重心をシーンの範囲で 0〜1023 に量子化し、ビットを交互に並べる。</summary>
    public static uint Morton(double cx, double cy, double cz, Vec3d min, Vec3d inv)
    {
        static uint Q(double v, double lo, double s)
        {
            double t = (v - lo) * s;
            return t <= 0 ? 0u : t >= 1023 ? 1023u : (uint)t;
        }
        return Expand(Q(cx, min.X, inv.X)) << 2 | Expand(Q(cy, min.Y, inv.Y)) << 1 | Expand(Q(cz, min.Z, inv.Z));
    }

    /// <summary>10 ビットを 3 ビットおきに広げる。</summary>
    public static uint Expand(uint v)
    {
        v = (v * 0x00010001u) & 0xFF0000FFu;
        v = (v * 0x00000101u) & 0x0F00F00Fu;
        v = (v * 0x00000011u) & 0xC30C30C3u;
        v = (v * 0x00000005u) & 0x49249249u;
        return v;
    }

    /// <summary>量子化の倍率 (範囲が 0 の軸は 0)。</summary>
    public static Vec3d QuantScale(Aabb centroidBounds)
    {
        var s = centroidBounds.Size;
        static double F(double e) => e > 0 ? 1023.0 / e : 0;
        return new Vec3d(F(s.X), F(s.Y), F(s.Z));
    }

    /// <summary>CPU で作る (倍精度)。</summary>
    public static Lbvh Build(ReadOnlySpan<Aabb> boxes)
    {
        int n = boxes.Length;
        if (n == 0) return new Lbvh([], []);
        var cb = Aabb.Empty;
        foreach (var b in boxes) cb = cb.Union(b.Center);
        var inv = QuantScale(cb);
        var keys = new ulong[n];
        for (int i = 0; i < n; i++)
        {
            var c = boxes[i].Center;
            keys[i] = (ulong)Morton(c.X, c.Y, c.Z, cb.Min, inv) << 32 | (uint)i;   // 下位に番号: 全部異なる
        }
        Array.Sort(keys);
        var order = new int[n];
        for (int i = 0; i < n; i++) order[i] = (int)(uint)keys[i];
        var nodes = new LbvhNode[Math.Max(1, 2 * n - 1)];
        BuildTopology(keys, nodes);
        for (int i = 0; i < n; i++)
        {
            ref var leaf = ref nodes[n - 1 + i];
            var b = boxes[order[i]];
            leaf.MinX = b.Min.X; leaf.MinY = b.Min.Y; leaf.MinZ = b.Min.Z;
            leaf.MaxX = b.Max.X; leaf.MaxY = b.Max.Y; leaf.MaxZ = b.Max.Z;
            leaf.Left = leaf.Right = -1;
        }
        Refit(nodes, n);
        return new Lbvh(nodes, order);
    }

    /// <summary>並べ替え済みの (互いに異なる) キーから内部節の親子関係を作る。各内部節は独立 (GPU でも同じ式)。</summary>
    public static void BuildTopology(ReadOnlySpan<ulong> keys, Span<LbvhNode> nodes)
    {
        int n = keys.Length;
        nodes[0].Parent = -1;
        for (int i = 0; i < n - 1; i++)
        {
            var (l, r) = Children(keys, i);
            nodes[i].Left = l;
            nodes[i].Right = r;
            nodes[l].Parent = i;
            nodes[r].Parent = i;
        }
    }

    /// <summary>キーの共通接頭辞の長さ。範囲外は -1。</summary>
    public static int Delta(ReadOnlySpan<ulong> k, int i, int j) =>
        j < 0 || j >= k.Length ? -1 : BitOperations.LeadingZeroCount(k[i] ^ k[j]);

    /// <summary>内部節 i の子 (通し番号)。Karras 2012 の Algorithm 1。</summary>
    public static (int Left, int Right) Children(ReadOnlySpan<ulong> k, int i)
    {
        int n = k.Length;
        int d = Delta(k, i, i + 1) - Delta(k, i, i - 1) >= 0 ? 1 : -1;
        int dmin = Delta(k, i, i - d);
        int lmax = 2;
        while (Delta(k, i, i + lmax * d) > dmin) lmax *= 2;
        int l = 0;
        for (int t = lmax / 2; t >= 1; t /= 2)
            if (Delta(k, i, i + (l + t) * d) > dmin) l += t;
        int j = i + l * d;
        int dnode = Delta(k, i, j);
        int s = 0, tt = l;
        do
        {
            tt = (tt + 1) >> 1;
            if (Delta(k, i, i + (s + tt) * d) > dnode) s += tt;
        } while (tt > 1);
        int gamma = i + s * d + Math.Min(d, 0);
        int left = Math.Min(i, j) == gamma ? n - 1 + gamma : gamma;
        int right = Math.Max(i, j) == gamma + 1 ? n - 1 + gamma + 1 : gamma + 1;
        return (left, right);
    }

    /// <summary>内部節の境界箱を葉から作り直す (葉の箱を変えたあとにも使う)。後順で回る。</summary>
    public static void Refit(Span<LbvhNode> nodes, int n)
    {
        if (n <= 1) return;
        var stack = new Stack<(int Node, bool Visited)>();
        stack.Push((0, false));
        while (stack.Count > 0)
        {
            var (i, visited) = stack.Pop();
            if (i >= n - 1) continue;
            if (!visited)
            {
                stack.Push((i, true));
                stack.Push((nodes[i].Left, false));
                stack.Push((nodes[i].Right, false));
                continue;
            }
            ref var p = ref nodes[i];
            ref readonly var a = ref nodes[p.Left];
            ref readonly var b = ref nodes[p.Right];
            p.MinX = Math.Min(a.MinX, b.MinX); p.MinY = Math.Min(a.MinY, b.MinY); p.MinZ = Math.Min(a.MinZ, b.MinZ);
            p.MaxX = Math.Max(a.MaxX, b.MaxX); p.MaxY = Math.Max(a.MaxY, b.MaxY); p.MaxZ = Math.Max(a.MaxZ, b.MaxZ);
        }
    }

    /// <summary>
    /// 光線が当たりうる葉の要素を近い順とは限らない順で調べ、hit(要素, 現在の最小 t) が返す t で範囲を狭める。
    /// hit は当たらなければ +∞ を返す。同じ t の候補を落とさないよう、箱の判定は t ≤ 最小 で行う。
    /// </summary>
    public void Traverse(in Shapes.Ray ray, double tMax, Func<int, double, double> hit)
    {
        if (Count == 0) return;
        var inv = new Vec3d(1 / ray.Direction.X, 1 / ray.Direction.Y, 1 / ray.Direction.Z);
        Span<int> stack = stackalloc int[64];
        int sp = 0;
        stack[sp++] = 0;
        double best = tMax;
        while (sp > 0)
        {
            int node = stack[--sp];
            ref readonly var nd = ref Nodes[node];
            if (!SlabHit(nd, ray.Origin, inv, best)) continue;
            if (IsLeaf(node))
            {
                double t = hit(LeafItem(node), best);
                if (t < best) best = t;
                continue;
            }
            stack[sp++] = nd.Left;
            stack[sp++] = nd.Right;
        }
    }

    private static bool SlabHit(in LbvhNode b, Vec3d o, Vec3d inv, double tMax)
    {
        double t0 = 0, t1 = tMax;
        Axis(b.MinX, b.MaxX, o.X, inv.X, ref t0, ref t1);
        Axis(b.MinY, b.MaxY, o.Y, inv.Y, ref t0, ref t1);
        Axis(b.MinZ, b.MaxZ, o.Z, inv.Z, ref t0, ref t1);
        return t0 <= t1;
    }

    private static void Axis(double lo, double hi, double o, double inv, ref double t0, ref double t1)
    {
        double a = (lo - o) * inv, b = (hi - o) * inv;
        if (double.IsNaN(a) || double.IsNaN(b)) return;   // 方向 0 で原点が面上 (0×∞): その軸は制約なしとみなす
        if (a > b) (a, b) = (b, a);
        if (a > t0) t0 = a;
        if (b < t1) t1 = b;
    }
}
