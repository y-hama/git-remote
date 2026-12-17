using Env3D.Core.Mathematics;

namespace Env3D.Physics.Electromagnetism.Particles;

/// <summary>
/// 粒子どうしのクーロン力の電場 (設計 07 §3)。粒子が少なければ直接総和、多ければ Barnes-Hut 木 (O(N log N))。
/// 正負の電荷が混ざるので、節ごとに |q| で重み付けした中心のまわりの単極・双極子・四重極を持つ
/// (重力のように全質量の重心では展開できない。全電荷が 0 の節では双極子が主になる)。
/// 節の大きさ s、展開の中心までの距離 d、展開の中心と箱の中心の距離 δ について d ≥ s/θ + δ なら節をまとめる。
/// θ の既定 0.25 は、6,000 個の一様な乱雑な配置で誤差 (電場の二乗平均に対する比) の中央値 5e-5〜8e-5 (0.3 では 1e-4〜1.7e-4)。
/// 木は粒子の番号順に決まった手順で作り、各点の和は木を同じ順に辿るので、並列でも結果は決定的。
/// 軟化長 ε: 直接の和は q R/(|R|² + ε²)^{3/2}。
/// </summary>
public sealed class CoulombTree(double k, double theta = 0.25, double softening = 0)
{
    public const int LeafSize = 8;
    /// <summary>この数以下なら木を作らず直接総和 (厳密)。</summary>
    public const int DefaultDirectThreshold = 1500;
    public int DirectThreshold { get; init; } = DefaultDirectThreshold;
    /// <summary>これより多い粒子では θ を 0.5 に広げる (誤差の中央値は電場の二乗平均の 1e-3〜2e-3。計算は 0.25 の約 5 分の 1。10 万個を実時間で動かすため、V07-9)。</summary>
    public const int LargeThreshold = 20000;
    /// <summary>粒子の数に応じた θ (少なければ 0.25、多ければ 0.5)。</summary>
    public static double ThetaFor(int count) => count > LargeThreshold ? 0.5 : 0.25;
    public double K { get; } = k;
    public double Theta { get; } = theta;
    public double Softening { get; } = softening;

    private struct Node
    {
        public Vec3d Box; public double Half;
        public double Q; public Vec3d C, P;
        public double Qxx, Qyy, Qzz, Qxy, Qxz, Qyz;
        public double Delta;
        public int First, Count, Child0;
    }

    private Node[] _n = new Node[64];
    private int _nodes;
    private int[] _order = [];
    private Vec3d[] _x = [];
    private double[] _q = [];
    private int _count;
    private bool _direct;

    public int Count => _count;
    /// <summary>木を作らず直接総和しているか。</summary>
    public bool Direct => _direct;

    /// <summary>節の配列での並び (GPU 版 GpuCoulomb と共有): double 18 個 = 箱の中心 3・半分の大きさ・Q・展開の中心 3・双極子 3・四重極 6・δ、int 3 個 = 最初・数・最初の子。</summary>
    public const int NodeDoubles = 18, NodeInts = 3;

    /// <summary>作った木を平らな配列に書き出し、節の数を返す (Direct のときは 0)。</summary>
    public int Flatten(ref double[] nd, ref int[] ni, ref int[] order)
    {
        if (_direct) return 0;
        if (nd.Length < _nodes * NodeDoubles) nd = new double[_nodes * NodeDoubles];
        if (ni.Length < _nodes * NodeInts) ni = new int[_nodes * NodeInts];
        if (order.Length < _count) order = new int[_count];
        Array.Copy(_order, order, _count);
        for (int k = 0; k < _nodes; k++)
        {
            ref var n = ref _n[k];
            int o = k * NodeDoubles;
            nd[o] = n.Box.X; nd[o + 1] = n.Box.Y; nd[o + 2] = n.Box.Z; nd[o + 3] = n.Half; nd[o + 4] = n.Q;
            nd[o + 5] = n.C.X; nd[o + 6] = n.C.Y; nd[o + 7] = n.C.Z; nd[o + 8] = n.P.X; nd[o + 9] = n.P.Y; nd[o + 10] = n.P.Z;
            nd[o + 11] = n.Qxx; nd[o + 12] = n.Qyy; nd[o + 13] = n.Qzz; nd[o + 14] = n.Qxy; nd[o + 15] = n.Qxz; nd[o + 16] = n.Qyz; nd[o + 17] = n.Delta;
            ni[k * NodeInts] = n.First; ni[k * NodeInts + 1] = n.Count; ni[k * NodeInts + 2] = n.Child0;
        }
        return _nodes;
    }

    /// <summary>電荷 q の点 x から木を作る (配列はそのまま覗くので、評価が終わるまで書き換えないこと)。</summary>
    public void Build(Vec3d[] x, double[] q, int count)
    {
        _x = x; _q = q; _count = count;
        _direct = count <= DirectThreshold;
        _nodes = 0;
        if (_direct || count == 0) return;
        if (_order.Length < count) _order = new int[count];
        for (int i = 0; i < count; i++) _order[i] = i;
        var lo = x[0]; var hi = x[0];
        for (int i = 1; i < count; i++)
        {
            lo = new Vec3d(Math.Min(lo.X, x[i].X), Math.Min(lo.Y, x[i].Y), Math.Min(lo.Z, x[i].Z));
            hi = new Vec3d(Math.Max(hi.X, x[i].X), Math.Max(hi.Y, x[i].Y), Math.Max(hi.Z, x[i].Z));
        }
        var d = hi - lo;
        double half = 0.5 * Math.Max(d.X, Math.Max(d.Y, d.Z)) * (1 + 1e-12) + 1e-300;
        Fill(Alloc(), 0.5 * (lo + hi), half, 0, count, 0, half);
    }

    private int Alloc()
    {
        if (_nodes == _n.Length) Array.Resize(ref _n, _n.Length * 2);
        return _nodes++;
    }

    private int[] _tmp = [];

    /// <summary>節 ni を埋め、必要なら 8 個の子を末尾に続けて確保して分ける (配列が伸びるので参照は持ち越さない)。</summary>
    private void Fill(int ni, Vec3d box, double half, int first, int count, int depth, double rootHalf)
    {
        _n[ni] = new Node { Box = box, Half = half, First = first, Count = count, Child0 = -1, C = box };
        if (count == 0) return;
        Moments(ni);
        // 葉: 少ないか、同じ位置に重なって分けられないとき
        if (count <= LeafSize || depth >= 60 || half < 1e-12 * rootHalf) return;
        // 八つに分ける (番号順を保つ数え上げ)
        Span<int> cnt = stackalloc int[8];
        for (int i = 0; i < count; i++) cnt[Octant(_x[_order[first + i]], box)]++;
        Span<int> start = stackalloc int[8];
        for (int o = 1; o < 8; o++) start[o] = start[o - 1] + cnt[o - 1];
        Span<int> fill = stackalloc int[8];
        start.CopyTo(fill);
        if (_tmp.Length < count) _tmp = new int[count];
        for (int i = 0; i < count; i++) { int p = _order[first + i]; _tmp[fill[Octant(_x[p], box)]++] = p; }
        Array.Copy(_tmp, 0, _order, first, count);
        int child0 = _nodes;
        for (int o = 0; o < 8; o++) Alloc();
        _n[ni].Child0 = child0;
        double h = 0.5 * half;
        for (int o = 0; o < 8; o++)
        {
            var c = box + new Vec3d((o & 1) != 0 ? h : -h, (o & 2) != 0 ? h : -h, (o & 4) != 0 ? h : -h);
            Fill(child0 + o, c, h, first + start[o], cnt[o], depth + 1, rootHalf);
        }
    }

    private static int Octant(Vec3d p, Vec3d c) => (p.X >= c.X ? 1 : 0) | (p.Y >= c.Y ? 2 : 0) | (p.Z >= c.Z ? 4 : 0);

    /// <summary>節の粒子から、展開の中心・単極・双極子・四重極 (3 r rᵀ − |r|² I) を求める。</summary>
    private void Moments(int ni)
    {
        ref var nd = ref _n[ni];
        double q = 0, abs = 0; var cw = Vec3d.Zero;
        for (int i = 0; i < nd.Count; i++)
        {
            int p = _order[nd.First + i];
            q += _q[p]; double a = Math.Abs(_q[p]); abs += a; cw += a * _x[p];
        }
        var c = abs > 0 ? cw / abs : nd.Box;
        var dip = Vec3d.Zero; double xx = 0, yy = 0, zz = 0, xy = 0, xz = 0, yz = 0;
        for (int i = 0; i < nd.Count; i++)
        {
            int p = _order[nd.First + i];
            var r = _x[p] - c; double qq = _q[p], r2 = r.LengthSquared;
            dip += qq * r;
            xx += qq * (3 * r.X * r.X - r2); yy += qq * (3 * r.Y * r.Y - r2); zz += qq * (3 * r.Z * r.Z - r2);
            xy += qq * 3 * r.X * r.Y; xz += qq * 3 * r.X * r.Z; yz += qq * 3 * r.Y * r.Z;
        }
        nd.Q = q; nd.C = c; nd.P = dip;
        nd.Qxx = xx; nd.Qyy = yy; nd.Qzz = zz; nd.Qxy = xy; nd.Qxz = xz; nd.Qyz = yz;
        nd.Delta = (c - nd.Box).Length;
    }

    /// <summary>点 x の電場 (self は自分自身の番号。−1 なら外の点)。</summary>
    public Vec3d Field(Vec3d x, int self = -1)
    {
        var e = Vec3d.Zero;
        double eps2 = Softening * Softening;
        if (_direct)
        {
            for (int j = 0; j < _count; j++)
            {
                if (j == self) continue;
                var r = x - _x[j]; double r2 = r.LengthSquared + eps2;
                if (r2 == 0) continue;
                e += r * (_q[j] / (r2 * Math.Sqrt(r2)));
            }
            return K * e;
        }
        if (_nodes == 0) return Vec3d.Zero;
        Span<int> stack = stackalloc int[512];
        int sp = 0;
        stack[sp++] = 0;
        while (sp > 0)
        {
            ref var nd = ref _n[stack[--sp]];
            if (nd.Count == 0) continue;
            var R = x - nd.C;
            double d = R.Length;
            // 遠ければまとめる (自分を含む節は箱の中なので遠くならない)
            if (d >= 2 * nd.Half / Theta + nd.Delta) { e += Multipole(nd, R, d); continue; }
            if (nd.Child0 < 0)
            {
                for (int i = 0; i < nd.Count; i++)
                {
                    int j = _order[nd.First + i];
                    if (j == self) continue;
                    var r = x - _x[j]; double r2 = r.LengthSquared + eps2;
                    if (r2 == 0) continue;
                    e += r * (_q[j] / (r2 * Math.Sqrt(r2)));
                }
                continue;
            }
            if (sp + 8 > stack.Length) throw new InvalidOperationException("木が深すぎます");
            for (int o = 7; o >= 0; o--) stack[sp++] = nd.Child0 + o;
        }
        return K * e;
    }

    private static Vec3d Multipole(in Node nd, Vec3d R, double r)
    {
        double r2 = r * r, ir3 = 1 / (r2 * r), ir5 = ir3 / r2, ir7 = ir5 / r2;
        var e = nd.Q * ir3 * R;
        double pr = Vec3d.Dot(nd.P, R);
        e += 3 * pr * ir5 * R - ir3 * nd.P;
        var qr = new Vec3d(nd.Qxx * R.X + nd.Qxy * R.Y + nd.Qxz * R.Z, nd.Qxy * R.X + nd.Qyy * R.Y + nd.Qyz * R.Z, nd.Qxz * R.X + nd.Qyz * R.Y + nd.Qzz * R.Z);
        double rqr = Vec3d.Dot(R, qr);
        e += 2.5 * rqr * ir7 * R - ir5 * qr;
        return e;
    }

    /// <summary>直接総和の静電エネルギー (監視用、O(N²)。粒子が多いときは木で数える)。</summary>
    public double Energy()
    {
        double u = 0, eps2 = Softening * Softening;
        if (_direct)
        {
            for (int i = 0; i < _count; i++)
                for (int j = i + 1; j < _count; j++)
                    u += _q[i] * _q[j] / Math.Sqrt((_x[i] - _x[j]).LengthSquared + eps2);
            return K * u;
        }
        // 木: 各点の電位の半分の和 (各点は並列、和は番号順で決定的)
        var phi = new double[_count];
        Parallel.For(0, _count, i => phi[i] = Potential(_x[i], i));
        for (int i = 0; i < _count; i++) u += 0.5 * _q[i] * phi[i];
        return u;
    }

    /// <summary>点 x の電位 (k を含む)。</summary>
    public double Potential(Vec3d x, int self = -1)
    {
        double phi = 0, eps2 = Softening * Softening;
        if (_direct)
        {
            for (int j = 0; j < _count; j++)
                if (j != self) { double r2 = (x - _x[j]).LengthSquared + eps2; if (r2 > 0) phi += _q[j] / Math.Sqrt(r2); }
            return K * phi;
        }
        Span<int> stack = stackalloc int[512];
        int sp = 0;
        stack[sp++] = 0;
        while (sp > 0)
        {
            ref var nd = ref _n[stack[--sp]];
            if (nd.Count == 0) continue;
            var R = x - nd.C;
            double d = R.Length;
            if (d >= 2 * nd.Half / Theta + nd.Delta)
            {
                double r2 = d * d, ir = 1 / d, ir3 = ir / r2, ir5 = ir3 / r2;
                var qr = new Vec3d(nd.Qxx * R.X + nd.Qxy * R.Y + nd.Qxz * R.Z, nd.Qxy * R.X + nd.Qyy * R.Y + nd.Qyz * R.Z, nd.Qxz * R.X + nd.Qyz * R.Y + nd.Qzz * R.Z);
                phi += nd.Q * ir + Vec3d.Dot(nd.P, R) * ir3 + 0.5 * Vec3d.Dot(R, qr) * ir5;
                continue;
            }
            if (nd.Child0 < 0)
            {
                for (int i = 0; i < nd.Count; i++)
                {
                    int j = _order[nd.First + i];
                    if (j == self) continue;
                    double r2 = (x - _x[j]).LengthSquared + eps2;
                    if (r2 > 0) phi += _q[j] / Math.Sqrt(r2);
                }
                continue;
            }
            for (int o = 7; o >= 0; o--) stack[sp++] = nd.Child0 + o;
        }
        return K * phi;
    }
}
