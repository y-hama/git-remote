using Env3D.Compute;
using ILGPU;
using ILGPU.Runtime;

namespace Env3D.Geometry.Bvh;

/// <summary>GPU 用の LBVH 節 (単精度・カメラ相対など原点を寄せた座標)。並びは LbvhNode と同じ。</summary>
public struct GpuLbvhNode
{
    public float MinX, MinY, MinZ, MaxX, MaxY, MaxZ;
    public int Left, Right, Parent;
}

/// <summary>
/// GPU で LBVH を作る (設計 04 §5)。モートン符号 → 安定な基数ソート → 内部節を独立に作る → 葉から上へ箱をまとめる。
/// 箱のまとめは min/max なので順序に依らず、木と箱は入力だけで決まる (決定的)。
/// 同じ単精度の入力なら CPU の <see cref="BuildReference"/> とビット単位で一致する。
/// </summary>
public sealed class GpuLbvh
{
    private readonly Accelerator _accel;
    private readonly RadixSort _sort;
    private readonly Action<AcceleratorStream, Index1D, ArrayView<GpuBox>, ArrayView<uint>, ArrayView<int>, GpuBox> _morton;
    private readonly Action<AcceleratorStream, Index1D, ArrayView<uint>, ArrayView<int>, ArrayView<ulong>> _combine;
    private readonly Action<AcceleratorStream, Index1D, ArrayView<ulong>, ArrayView<GpuLbvhNode>, int> _topology;
    private readonly Action<AcceleratorStream, Index1D, ArrayView<GpuBox>, ArrayView<int>, ArrayView<GpuLbvhNode>, ArrayView<int>, int> _bounds;

    /// <summary>軸に沿った箱 (単精度)。</summary>
    public struct GpuBox
    {
        public float MinX, MinY, MinZ, MaxX, MaxY, MaxZ;
        public GpuBox(float minX, float minY, float minZ, float maxX, float maxY, float maxZ)
        {
            MinX = minX; MinY = minY; MinZ = minZ; MaxX = maxX; MaxY = maxY; MaxZ = maxZ;
        }
    }

    public GpuLbvh(Accelerator accel)
    {
        _accel = accel;
        _sort = new RadixSort(accel);
        _morton = accel.LoadAutoGroupedKernel<Index1D, ArrayView<GpuBox>, ArrayView<uint>, ArrayView<int>, GpuBox>(MortonKernel);
        _combine = accel.LoadAutoGroupedKernel<Index1D, ArrayView<uint>, ArrayView<int>, ArrayView<ulong>>(CombineKernel);
        _topology = accel.LoadAutoGroupedKernel<Index1D, ArrayView<ulong>, ArrayView<GpuLbvhNode>, int>(TopologyKernel);
        _bounds = accel.LoadAutoGroupedKernel<Index1D, ArrayView<GpuBox>, ArrayView<int>, ArrayView<GpuLbvhNode>, ArrayView<int>, int>(BoundsKernel);
    }

    /// <summary>量子化の範囲 (重心の最小と倍率)。MinX.. に最小、MaxX.. に倍率を入れる。</summary>
    public static GpuBox Quantization(ReadOnlySpan<GpuBox> boxes)
    {
        float lx = float.MaxValue, ly = float.MaxValue, lz = float.MaxValue;
        float hx = float.MinValue, hy = float.MinValue, hz = float.MinValue;
        foreach (var b in boxes)
        {
            float cx = Center(b.MinX, b.MaxX), cy = Center(b.MinY, b.MaxY), cz = Center(b.MinZ, b.MaxZ);
            lx = Math.Min(lx, cx); ly = Math.Min(ly, cy); lz = Math.Min(lz, cz);
            hx = Math.Max(hx, cx); hy = Math.Max(hy, cy); hz = Math.Max(hz, cz);
        }
        static float S(float e) => e > 0 ? 1023f / e : 0f;
        return new GpuBox(lx, ly, lz, S(hx - lx), S(hy - ly), S(hz - lz));
    }

    private static float Center(float lo, float hi) => 0.5f * (lo + hi);

    private static uint Q(float v, float lo, float s)
    {
        float t = (v - lo) * s;
        return t <= 0f ? 0u : t >= 1023f ? 1023u : (uint)t;
    }

    /// <summary>単精度のモートン符号 (CPU / GPU で同じ式)。</summary>
    public static uint MortonF(in GpuBox b, in GpuBox q) =>
        Lbvh.Expand(Q(Center(b.MinX, b.MaxX), q.MinX, q.MaxX)) << 2
        | Lbvh.Expand(Q(Center(b.MinY, b.MaxY), q.MinY, q.MaxY)) << 1
        | Lbvh.Expand(Q(Center(b.MinZ, b.MaxZ), q.MinZ, q.MaxZ));

    private static void MortonKernel(Index1D i, ArrayView<GpuBox> boxes, ArrayView<uint> keys, ArrayView<int> idx, GpuBox q)
    {
        keys[i] = MortonF(boxes[i], q);
        idx[i] = i;
    }

    private static void CombineKernel(Index1D i, ArrayView<uint> keys, ArrayView<int> idx, ArrayView<ulong> full)
    {
        full[i] = (ulong)keys[i] << 32 | (uint)idx[i];
    }

    private static int Delta(ArrayView<ulong> k, int n, int i, int j)
    {
        if (j < 0 || j >= n) return -1;
        ulong x = k[i] ^ k[j];
        // 先頭の 0 の数 (キーは全部異なるので x != 0)
        int c = 0;
        for (int b = 63; b >= 0 && ((x >> b) & 1UL) == 0; b--) c++;
        return c;
    }

    /// <summary>内部節 i の子と親。Lbvh.Children と同じ式。</summary>
    private static void TopologyKernel(Index1D idx, ArrayView<ulong> k, ArrayView<GpuLbvhNode> nodes, int n)
    {
        int i = idx;
        int d = Delta(k, n, i, i + 1) - Delta(k, n, i, i - 1) >= 0 ? 1 : -1;
        int dmin = Delta(k, n, i, i - d);
        int lmax = 2;
        while (Delta(k, n, i, i + lmax * d) > dmin) lmax *= 2;
        int l = 0;
        for (int t = lmax / 2; t >= 1; t /= 2)
            if (Delta(k, n, i, i + (l + t) * d) > dmin) l += t;
        int j = i + l * d;
        int dnode = Delta(k, n, i, j);
        int s = 0, tt = l;
        do
        {
            tt = (tt + 1) >> 1;
            if (Delta(k, n, i, i + (s + tt) * d) > dnode) s += tt;
        } while (tt > 1);
        int gamma = i + s * d + Math.Min(d, 0);
        int left = Math.Min(i, j) == gamma ? n - 1 + gamma : gamma;
        int right = Math.Max(i, j) == gamma + 1 ? n - 1 + gamma + 1 : gamma + 1;
        nodes[i].Left = left;
        nodes[i].Right = right;
        nodes[left].Parent = i;
        nodes[right].Parent = i;
        if (i == 0) nodes[0].Parent = -1;
    }

    /// <summary>葉を書き、根まで上る。各内部節は 2 番目に着いたスレッドだけがまとめる。</summary>
    private static void BoundsKernel(Index1D leaf, ArrayView<GpuBox> boxes, ArrayView<int> order, ArrayView<GpuLbvhNode> nodes, ArrayView<int> flags, int n)
    {
        int node = n - 1 + leaf;
        var b = boxes[order[leaf]];
        var nd = nodes[node];
        nd.MinX = b.MinX; nd.MinY = b.MinY; nd.MinZ = b.MinZ;
        nd.MaxX = b.MaxX; nd.MaxY = b.MaxY; nd.MaxZ = b.MaxZ;
        nd.Left = -1; nd.Right = -1;
        nodes[node] = nd;
        MemoryFence.DeviceLevel();
        int p = nd.Parent;
        while (p >= 0)
        {
            if (Atomic.Add(ref flags[p], 1) == 0) return;   // もう片方の子がまだ
            MemoryFence.DeviceLevel();
            var pn = nodes[p];
            var a = nodes[pn.Left];
            var c = nodes[pn.Right];
            pn.MinX = Math.Min(a.MinX, c.MinX); pn.MinY = Math.Min(a.MinY, c.MinY); pn.MinZ = Math.Min(a.MinZ, c.MinZ);
            pn.MaxX = Math.Max(a.MaxX, c.MaxX); pn.MaxY = Math.Max(a.MaxY, c.MaxY); pn.MaxZ = Math.Max(a.MaxZ, c.MaxZ);
            nodes[p] = pn;
            MemoryFence.DeviceLevel();
            p = pn.Parent;
        }
    }

    /// <summary>GPU で作り、節と並び (葉 i の元の番号) をホストに返す。</summary>
    public (GpuLbvhNode[] Nodes, int[] Order) Build(GpuBox[] boxes)
    {
        int n = boxes.Length;
        if (n == 0) return ([], []);
        var q = Quantization(boxes);
        var s = _accel.DefaultStream;
        using var dBoxes = _accel.Allocate1D(boxes);
        using var keys = _accel.Allocate1D<uint>(n);
        using var idx = _accel.Allocate1D<int>(n);
        using var full = _accel.Allocate1D<ulong>(n);
        using var nodes = _accel.Allocate1D<GpuLbvhNode>(Math.Max(1, 2 * n - 1));
        using var flags = _accel.Allocate1D<int>(Math.Max(1, n - 1));
        nodes.MemSetToZero(s);
        flags.MemSetToZero(s);
        _morton(s, n, dBoxes.View, keys.View, idx.View, q);
        _sort.Sort(keys.View, idx.View, 30, s);
        _combine(s, n, keys.View, idx.View, full.View);
        if (n > 1) _topology(s, n - 1, full.View, nodes.View, n);
        else
        {
            // 要素 1 個: 葉 0 が根
            var one = new GpuLbvhNode[1];
            one[0].Parent = -1;
            nodes.View.CopyFromCPU(s, one);
        }
        _bounds(s, n, dBoxes.View, idx.View, nodes.View, flags.View, n);
        s.Synchronize();
        return (nodes.GetAsArray1D(), idx.GetAsArray1D());
    }

    /// <summary>CPU での基準 (同じ単精度の式・同じ並べ替え・同じ節の式)。</summary>
    public static (GpuLbvhNode[] Nodes, int[] Order) BuildReference(GpuBox[] boxes)
    {
        int n = boxes.Length;
        if (n == 0) return ([], []);
        var q = Quantization(boxes);
        var keys = new ulong[n];
        for (int i = 0; i < n; i++) keys[i] = (ulong)MortonF(boxes[i], q) << 32 | (uint)i;
        Array.Sort(keys);
        var order = new int[n];
        for (int i = 0; i < n; i++) order[i] = (int)(uint)keys[i];
        var topo = new LbvhNode[Math.Max(1, 2 * n - 1)];
        if (n > 1) Lbvh.BuildTopology(keys, topo); else topo[0].Parent = -1;
        var nodes = new GpuLbvhNode[topo.Length];
        for (int i = 0; i < nodes.Length; i++)
        {
            nodes[i].Left = i >= n - 1 ? -1 : topo[i].Left;
            nodes[i].Right = i >= n - 1 ? -1 : topo[i].Right;
            nodes[i].Parent = topo[i].Parent;
        }
        for (int i = 0; i < n; i++)
        {
            var b = boxes[order[i]];
            ref var nd = ref nodes[n - 1 + i];
            nd.MinX = b.MinX; nd.MinY = b.MinY; nd.MinZ = b.MinZ; nd.MaxX = b.MaxX; nd.MaxY = b.MaxY; nd.MaxZ = b.MaxZ;
        }
        if (n > 1) Fit(nodes, 0, n);
        return (nodes, order);

        // 内部節の子は番号が前後どちらにもあるので後順で回す
        static void Fit(GpuLbvhNode[] nodes, int i, int n)
        {
            if (i >= n - 1) return;
            ref var p = ref nodes[i];
            Fit(nodes, p.Left, n);
            Fit(nodes, p.Right, n);
            var a = nodes[p.Left];
            var c = nodes[p.Right];
            p.MinX = Math.Min(a.MinX, c.MinX); p.MinY = Math.Min(a.MinY, c.MinY); p.MinZ = Math.Min(a.MinZ, c.MinZ);
            p.MaxX = Math.Max(a.MaxX, c.MaxX); p.MaxY = Math.Max(a.MaxY, c.MaxY); p.MaxZ = Math.Max(a.MaxZ, c.MaxZ);
        }
    }
}
