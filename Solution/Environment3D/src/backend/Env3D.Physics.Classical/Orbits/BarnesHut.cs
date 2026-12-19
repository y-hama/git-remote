using Env3D.Core.Mathematics;

namespace Env3D.Physics.Classical.Orbits;

/// <summary>
/// Barnes-Hut 木による万有引力 (設計 06 §3、O(N log N))。八分木の節ごとに質量・重心・四重極モーメントを持ち、
/// 節の大きさ s と重心までの距離 d が d ≥ s/θ + δ (δ は重心と箱の中心の距離) なら節をまとめて (単極 + 四重極) 数える。葉 (LeafSize 個以下) は直接総和。
/// 木は質点の番号順に決まった手順で作り、各質点の和は木を同じ順に辿るので、並列でも結果は決定的。
/// 近似として登録する (適用範囲: 力の相対誤差の見積もり &lt; 1e-4)。θ の既定 0.3 は、1 万体のプラマー球で中央値 6e-5 (0.5 では 4e-4)。
/// </summary>
public sealed class BarnesHut(double g = DirectGravity.Newton, double theta = 0.3, double softening = 0) : IAccelerationField
{
    public const int LeafSize = 8;
    public double G { get; } = g;
    public double Theta { get; } = theta;
    public double Softening { get; } = softening;
    /// <summary>true なら Softening を 3 次のスプラインの軟化の半径 h とする (SplineSoftening)。h より近い節は必ず開いて粒子ごとに数える。CPU のみ。</summary>
    public bool Spline { get; init; }

    private struct Node
    {
        public Vec3d Center;      // 箱の中心
        public double Half;       // 箱の半分の大きさ
        public double Mass;
        public Vec3d Com;
        // 四重極 (重心まわり、トレースなし): Q = Σ m (3 r rᵀ − |r|² I)
        public double Qxx, Qyy, Qzz, Qxy, Qxz, Qyz;
        public int First, Count;  // 葉なら _order[First..First+Count)
        public int Child0;        // 子の最初の番号 (8 個並ぶ。-1 なら葉)
    }

    /// <summary>節の置き場 (並列に作る部分木はそれぞれ別の置き場に作ってからつなぐ)。</summary>
    private sealed class Pool
    {
        public Node[] N = new Node[64];
        public int Count;

        public int Alloc(Vec3d center, double half, int first, int count)
        {
            if (Count == N.Length) Array.Resize(ref N, N.Length * 2);
            N[Count] = new Node { Center = center, Half = half, First = first, Count = count, Child0 = -1 };
            return Count++;
        }
    }

    /// <summary>この数より多い質点なら、上の 2 段を分けた後の 64 個の部分木を並列に作る (結果は順に作るのと同じ)。</summary>
    public int ParallelBuildThreshold { get; init; } = 20000;
    private const int ParallelDepth = 2;

    private readonly Pool _main = new();
    private Pool[] _subs = [];   // 部分木の置き場 (使い回す)
    private Node[] _nodes = [];
    private int _nodeCount;
    private int[] _order = [];
    private int[] _oct = [], _tmp = [];   // 並べ替えの作業域 (節ごとに確保しない。部分木どうしは範囲が重ならない)

    /// <summary>
    /// 今の位置で木を作る。木の形・質点の並び・各節の値は並列かどうかによらず同じ (部分木は決まった順につなぐ)。
    /// </summary>
    private void Build(Particles p)
    {
        int n = p.Count;
        if (_order.Length != n) { _order = new int[n]; _oct = new int[n]; _tmp = new int[n]; }
        for (int i = 0; i < n; i++) _order[i] = i;
        var lo = new Vec3d(double.MaxValue, double.MaxValue, double.MaxValue);
        var hi = new Vec3d(double.MinValue, double.MinValue, double.MinValue);
        foreach (var x in p.X)
        {
            lo = new Vec3d(Math.Min(lo.X, x.X), Math.Min(lo.Y, x.Y), Math.Min(lo.Z, x.Z));
            hi = new Vec3d(Math.Max(hi.X, x.X), Math.Max(hi.Y, x.Y), Math.Max(hi.Z, x.Z));
        }
        var c = 0.5 * (lo + hi);
        double half = 0.5 * Math.Max(hi.X - lo.X, Math.Max(hi.Y - lo.Y, hi.Z - lo.Z)) * (1 + 1e-9) + 1e-300;
        var main = _main;
        main.Count = 0;
        int root = main.Alloc(c, half, 0, n);
        if (n <= ParallelBuildThreshold)
        {
            Split(main, p, root, 0, null);
        }
        else
        {
            // 上の段は順に分け (値は後で)、そこから下の部分木を並列に作ってつなぐ
            var deferred = new List<int>();
            Split(main, p, root, 0, deferred);
            int top = main.Count;
            if (_subs.Length < deferred.Count)
            {
                int old = _subs.Length;
                Array.Resize(ref _subs, deferred.Count);
                for (int k = old; k < _subs.Length; k++) _subs[k] = new Pool();
            }
            var subs = _subs;
            if (main.N.Length < 2 * n / LeafSize * 8 + 16) Array.Resize(ref main.N, 2 * n / LeafSize * 8 + 16);
            Parallel.For(0, deferred.Count, k =>
            {
                ref var r = ref main.N[deferred[k]];
                var sub = subs[k];
                sub.Count = 0;
                sub.Alloc(r.Center, r.Half, r.First, r.Count);
                Split(sub, p, 0, ParallelDepth, null);
                subs[k] = sub;
            });
            for (int k = 0; k < deferred.Count; k++)
            {
                var sub = subs[k];
                int offset = main.Count - 1;   // 部分木の節 s (≥ 1) は main の offset + s へ
                static Node Map(Node x, int off) { if (x.Child0 >= 0) x.Child0 += off; return x; }
                main.N[deferred[k]] = Map(sub.N[0], offset);
                int need = main.Count + sub.Count - 1;
                if (main.N.Length < need) Array.Resize(ref main.N, Math.Max(need, main.N.Length * 2));
                for (int s = 1; s < sub.Count; s++) main.N[main.Count++] = Map(sub.N[s], offset);
            }
            // 上の段の値を、子 (番号が親より大きい) から順に
            for (int k = top - 1; k >= 0; k--)
                if (main.N[k].Child0 >= 0 && !deferred.Contains(k)) Aggregate(main.N, p, k);
        }
        _nodes = main.N;
        _nodeCount = main.Count;
    }

    /// <summary>
    /// 節 ni を分ける。deferred を渡すと、深さ ParallelDepth の節は分けずに deferred に積み、値 (質量など) も求めない (後で求める)。
    /// </summary>
    private void Split(Pool pool, Particles p, int ni, int depth, List<int>? deferred)
    {
        ref var nd = ref pool.N[ni];
        int first = nd.First, count = nd.Count;
        if (count > LeafSize && depth < 60)
        {
            if (deferred is not null && depth == ParallelDepth) { deferred.Add(ni); return; }
            // 八分の番号で安定に並べ替える (数え上げ)
            var center = nd.Center; double h = nd.Half * 0.5;
            Span<int> counts = stackalloc int[9];
            var oct = _oct.AsSpan(first, count);
            for (int k = 0; k < count; k++)
            {
                var x = p.X[_order[first + k]];
                int o = (x.X >= center.X ? 1 : 0) | (x.Y >= center.Y ? 2 : 0) | (x.Z >= center.Z ? 4 : 0);
                oct[k] = o; counts[o + 1]++;
            }
            for (int o = 0; o < 8; o++) counts[o + 1] += counts[o];
            var tmp = _tmp.AsSpan(first, count);
            Span<int> fill = stackalloc int[8];
            for (int o = 0; o < 8; o++) fill[o] = counts[o];
            for (int k = 0; k < count; k++) tmp[fill[oct[k]]++] = _order[first + k];
            tmp.CopyTo(_order.AsSpan(first, count));
            int child0 = pool.Count;
            for (int o = 0; o < 8; o++)
            {
                var cc = new Vec3d(center.X + ((o & 1) != 0 ? h : -h), center.Y + ((o & 2) != 0 ? h : -h), center.Z + ((o & 4) != 0 ? h : -h));
                pool.Alloc(cc, h, first + counts[o], counts[o + 1] - counts[o]);
            }
            pool.N[ni].Child0 = child0;
            for (int o = 0; o < 8; o++) Split(pool, p, child0 + o, depth + 1, deferred);
            if (deferred is not null) return;
        }
        Aggregate(pool.N, p, ni);
    }

    /// <summary>
    /// 質量・重心・四重極。葉は質点から、内部の節は子から (四重極は平行軸の定理で重心を移す) 求める。各階層で全質点を数え直さないので O(N)。
    /// </summary>
    private void Aggregate(Node[] nodes, Particles p, int ni)
    {
        ref var n2 = ref nodes[ni];
        int first = n2.First, count = n2.Count;
        double m = 0; var com = Vec3d.Zero;
        double qxx = 0, qyy = 0, qzz = 0, qxy = 0, qxz = 0, qyz = 0;
        if (n2.Child0 < 0)
        {
            for (int k = 0; k < count; k++) { int i = _order[first + k]; m += p.M[i]; com += p.M[i] * p.X[i]; }
            com = m > 0 ? com / m : n2.Center;
            for (int k = 0; k < count; k++)
            {
                int i = _order[first + k];
                AddPoint(ref qxx, ref qyy, ref qzz, ref qxy, ref qxz, ref qyz, p.M[i], p.X[i] - com);
            }
        }
        else
        {
            int c0 = n2.Child0;
            for (int o = 0; o < 8; o++) { ref var c = ref nodes[c0 + o]; m += c.Mass; com += c.Mass * c.Com; }
            com = m > 0 ? com / m : n2.Center;
            for (int o = 0; o < 8; o++)
            {
                ref var c = ref nodes[c0 + o];
                if (c.Count == 0) continue;
                qxx += c.Qxx; qyy += c.Qyy; qzz += c.Qzz; qxy += c.Qxy; qxz += c.Qxz; qyz += c.Qyz;
                AddPoint(ref qxx, ref qyy, ref qzz, ref qxy, ref qxz, ref qyz, c.Mass, c.Com - com);
            }
        }
        n2.Mass = m;
        n2.Com = com;
        n2.Qxx = qxx; n2.Qyy = qyy; n2.Qzz = qzz; n2.Qxy = qxy; n2.Qxz = qxz; n2.Qyz = qyz;
    }

    /// <summary>質量 m が重心から r の位置にあるときの四重極 m (3 r rᵀ − |r|² I) を足す。</summary>
    private static void AddPoint(ref double qxx, ref double qyy, ref double qzz, ref double qxy, ref double qxz, ref double qyz, double m, Vec3d r)
    {
        double r2 = r.LengthSquared;
        qxx += m * (3 * r.X * r.X - r2); qyy += m * (3 * r.Y * r.Y - r2); qzz += m * (3 * r.Z * r.Z - r2);
        qxy += m * 3 * r.X * r.Y; qxz += m * 3 * r.X * r.Z; qyz += m * 3 * r.Y * r.Z;
    }

    /// <summary>点 x (質点 self) が受ける加速度と、1 質量あたりの位置エネルギー。</summary>
    private (Vec3d A, double Phi) Eval(Particles p, int self)
    {
        var x = p.X[self];
        double e2 = Softening * Softening;
        bool spline = Spline && Softening > 0;
        double ax = 0, ay = 0, az = 0, phi = 0;
        Span<int> stack = stackalloc int[512];
        int sp = 0;
        stack[sp++] = 0;
        while (sp > 0)
        {
            ref var nd = ref _nodes[stack[--sp]];
            if (nd.Count == 0) continue;
            double dx = x.X - nd.Com.X, dy = x.Y - nd.Com.Y, dz = x.Z - nd.Com.Z;
            double d2 = dx * dx + dy * dy + dz * dz;
            double s = 2 * nd.Half;
            // 開くか: d < s/θ + δ (δ は重心と箱の中心の距離。重心が箱の端に寄った節を近くで使わない)、または点が箱の中
            bool inside = Math.Abs(x.X - nd.Center.X) <= nd.Half && Math.Abs(x.Y - nd.Center.Y) <= nd.Half && Math.Abs(x.Z - nd.Center.Z) <= nd.Half;
            double lim = s / Theta + (nd.Com - nd.Center).Length;
            if (spline) lim = Math.Max(lim, Softening + 0.8660254037844387 * s + (nd.Com - nd.Center).Length);
            if (inside || d2 < lim * lim)
            {
                if (nd.Child0 >= 0)
                {
                    for (int o = 7; o >= 0; o--) stack[sp++] = nd.Child0 + o;
                    continue;
                }
                for (int k = 0; k < nd.Count; k++)
                {
                    int j = _order[nd.First + k];
                    if (j == self) continue;
                    double rx = p.X[j].X - x.X, ry = p.X[j].Y - x.Y, rz = p.X[j].Z - x.Z;
                    if (spline)
                    {
                        SplineSoftening.Pair(rx * rx + ry * ry + rz * rz, Softening, out double fs, out double ps);
                        ax += p.M[j] * fs * rx; ay += p.M[j] * fs * ry; az += p.M[j] * fs * rz;
                        phi += p.M[j] * ps;
                        continue;
                    }
                    double r2 = rx * rx + ry * ry + rz * rz + e2, r = Math.Sqrt(r2);
                    double w = p.M[j] / (r2 * r);
                    ax += w * rx; ay += w * ry; az += w * rz;
                    phi -= p.M[j] / r;
                }
                continue;
            }
            // 単極 + 四重極 (d は重心から x へ)
            double dd = Math.Sqrt(d2), inv = 1 / dd, inv2 = inv * inv, inv3 = inv2 * inv, inv5 = inv3 * inv2, inv7 = inv5 * inv2;
            double qrx = nd.Qxx * dx + nd.Qxy * dy + nd.Qxz * dz;
            double qry = nd.Qxy * dx + nd.Qyy * dy + nd.Qyz * dz;
            double qrz = nd.Qxz * dx + nd.Qyz * dy + nd.Qzz * dz;
            double rqr = dx * qrx + dy * qry + dz * qrz;
            ax += -nd.Mass * dx * inv3 + qrx * inv5 - 2.5 * rqr * dx * inv7;
            ay += -nd.Mass * dy * inv3 + qry * inv5 - 2.5 * rqr * dy * inv7;
            az += -nd.Mass * dz * inv3 + qrz * inv5 - 2.5 * rqr * dz * inv7;
            phi -= nd.Mass * inv + 0.5 * rqr * inv5;
        }
        return (new Vec3d(G * ax, G * ay, G * az), G * phi);
    }

    /// <summary>節の実数の欄の数 (GPU 版へ渡す並び): 中心 3, 半分の大きさ, 質量, 重心 3, 四重極 6。</summary>
    internal const int NodeDoubles = 15;
    /// <summary>節の整数の欄の数: First, Count, Child0。</summary>
    internal const int NodeInts = 3;

    /// <summary>今の位置で木を作り、GPU 版のための平たい配列に書き出す (配列は足りなければ作り直す)。返り値は節の数。</summary>
    internal int BuildFlat(Particles p, ref double[] nd, ref int[] ni, ref int[] order)
    {
        Build(p);
        int c = _nodeCount;
        if (nd.Length < c * NodeDoubles) nd = new double[Math.Max(c * NodeDoubles, nd.Length * 2)];
        if (ni.Length < c * NodeInts) ni = new int[Math.Max(c * NodeInts, ni.Length * 2)];
        for (int k = 0; k < c; k++)
        {
            ref var n = ref _nodes[k];
            int o = k * NodeDoubles;
            nd[o] = n.Center.X; nd[o + 1] = n.Center.Y; nd[o + 2] = n.Center.Z; nd[o + 3] = n.Half; nd[o + 4] = n.Mass;
            nd[o + 5] = n.Com.X; nd[o + 6] = n.Com.Y; nd[o + 7] = n.Com.Z;
            nd[o + 8] = n.Qxx; nd[o + 9] = n.Qyy; nd[o + 10] = n.Qzz; nd[o + 11] = n.Qxy; nd[o + 12] = n.Qxz; nd[o + 13] = n.Qyz;
            nd[o + 14] = (n.Com - n.Center).Length;
            ni[k * NodeInts] = n.First; ni[k * NodeInts + 1] = n.Count; ni[k * NodeInts + 2] = n.Child0;
        }
        if (order.Length != _order.Length) order = new int[_order.Length];
        Array.Copy(_order, order, _order.Length);
        return c;
    }

    public void Accelerations(Particles p, Vec3d[] a)
    {
        if (p.Count == 0) return;
        Build(p);
        Parallel.For(0, p.Count, i => a[i] = Eval(p, i).A);
    }

    public double Potential(Particles p)
    {
        if (p.Count == 0) return 0;
        Build(p);
        var phi = new double[p.Count];
        Parallel.For(0, p.Count, i => phi[i] = Eval(p, i).Phi);
        double u = 0;
        for (int i = 0; i < p.Count; i++) u += 0.5 * p.M[i] * phi[i];
        return u;
    }
}
