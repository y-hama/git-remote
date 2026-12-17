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

    private Node[] _nodes = [];
    private int _nodeCount;
    private int[] _order = [];

    /// <summary>今の位置で木を作る。</summary>
    private void Build(Particles p)
    {
        int n = p.Count;
        if (_order.Length != n) _order = new int[n];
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
        _nodeCount = 0;
        if (_nodes.Length < 2 * n / LeafSize * 8 + 16) _nodes = new Node[2 * n / LeafSize * 8 + 16];
        int root = Alloc(c, half, 0, n);
        Split(p, root, 0);
    }

    private int Alloc(Vec3d center, double half, int first, int count)
    {
        if (_nodeCount == _nodes.Length) Array.Resize(ref _nodes, _nodes.Length * 2);
        _nodes[_nodeCount] = new Node { Center = center, Half = half, First = first, Count = count, Child0 = -1 };
        return _nodeCount++;
    }

    private void Split(Particles p, int ni, int depth)
    {
        ref var nd = ref _nodes[ni];
        int first = nd.First, count = nd.Count;
        if (count > LeafSize && depth < 60)
        {
            // 八分の番号で安定に並べ替える (数え上げ)
            var center = nd.Center; double h = nd.Half * 0.5;
            Span<int> counts = stackalloc int[9];
            var oct = new int[count];
            for (int k = 0; k < count; k++)
            {
                var x = p.X[_order[first + k]];
                int o = (x.X >= center.X ? 1 : 0) | (x.Y >= center.Y ? 2 : 0) | (x.Z >= center.Z ? 4 : 0);
                oct[k] = o; counts[o + 1]++;
            }
            for (int o = 0; o < 8; o++) counts[o + 1] += counts[o];
            var tmp = new int[count];
            Span<int> fill = stackalloc int[8];
            for (int o = 0; o < 8; o++) fill[o] = counts[o];
            for (int k = 0; k < count; k++) tmp[fill[oct[k]]++] = _order[first + k];
            Array.Copy(tmp, 0, _order, first, count);
            int child0 = _nodeCount;
            for (int o = 0; o < 8; o++)
            {
                var cc = new Vec3d(center.X + ((o & 1) != 0 ? h : -h), center.Y + ((o & 2) != 0 ? h : -h), center.Z + ((o & 4) != 0 ? h : -h));
                Alloc(cc, h, first + counts[o], counts[o + 1] - counts[o]);
            }
            _nodes[ni].Child0 = child0;
            for (int o = 0; o < 8; o++) Split(p, child0 + o, depth + 1);
        }
        // 質量・重心・四重極
        ref var n2 = ref _nodes[ni];
        double m = 0; var com = Vec3d.Zero;
        for (int k = 0; k < count; k++) { int i = _order[first + k]; m += p.M[i]; com += p.M[i] * p.X[i]; }
        n2.Mass = m;
        n2.Com = m > 0 ? com / m : n2.Center;
        double qxx = 0, qyy = 0, qzz = 0, qxy = 0, qxz = 0, qyz = 0;
        for (int k = 0; k < count; k++)
        {
            int i = _order[first + k];
            var r = p.X[i] - n2.Com; double mi = p.M[i], r2 = r.LengthSquared;
            qxx += mi * (3 * r.X * r.X - r2); qyy += mi * (3 * r.Y * r.Y - r2); qzz += mi * (3 * r.Z * r.Z - r2);
            qxy += mi * 3 * r.X * r.Y; qxz += mi * 3 * r.X * r.Z; qyz += mi * 3 * r.Y * r.Z;
        }
        n2.Qxx = qxx; n2.Qyy = qyy; n2.Qzz = qzz; n2.Qxy = qxy; n2.Qxz = qxz; n2.Qyz = qyz;
    }

    /// <summary>点 x (質点 self) が受ける加速度と、1 質量あたりの位置エネルギー。</summary>
    private (Vec3d A, double Phi) Eval(Particles p, int self)
    {
        var x = p.X[self];
        double e2 = Softening * Softening;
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
