using Env3D.Core.Mathematics;
using ILGPU;
using ILGPU.Runtime;

namespace Env3D.Physics.Electromagnetism.Particles;

/// <summary>
/// クーロン場の木 (CoulombTree) を GPU で辿る (S07-T07、V07-9)。木は CPU で作り (決定的)、各点の場を 1 スレッド 1 点で求める。
/// 辿る順・まとめる条件・足す順は CPU 版 CoulombTree.Field と同じなので、結果は丸めの違い程度で一致し、何度回しても同じ。
/// </summary>
public sealed class GpuCoulomb : IDisposable
{
    private const int StackSize = 512;
    private readonly Accelerator _accel;
    private readonly Action<Index1D, ArrayView<double>, ArrayView<int>, ArrayView<double>, ArrayView<double>, ArrayView<double>, ArrayView<int>, ArrayView<int>, ArrayView<double>, Params> _kernel;
    private MemoryBuffer1D<double, Stride1D.Dense>? _pts, _src, _q, _nd, _e;
    private MemoryBuffer1D<int, Stride1D.Dense>? _self, _ni, _order;
    private double[] _hp = [], _hs = [], _he = [], _hnd = [];
    private int[] _hni = [], _horder = [];

    public GpuCoulomb(Accelerator accel)
    {
        _accel = accel;
        _kernel = accel.LoadAutoGroupedStreamKernel<Index1D, ArrayView<double>, ArrayView<int>, ArrayView<double>, ArrayView<double>, ArrayView<double>, ArrayView<int>, ArrayView<int>, ArrayView<double>, Params>(Kernel);
    }

    public struct Params
    {
        public double InvTheta, E2, K;
    }

    private static void Kernel(Index1D i, ArrayView<double> pts, ArrayView<int> self, ArrayView<double> src, ArrayView<double> q,
        ArrayView<double> nd, ArrayView<int> ni, ArrayView<int> order, ArrayView<double> eo, Params prm)
    {
        const int D = CoulombTree.NodeDoubles, I = CoulombTree.NodeInts;
        double px = pts[i * 3], py = pts[i * 3 + 1], pz = pts[i * 3 + 2];
        int me = self[i];
        double ex = 0, ey = 0, ez = 0;
        var stack = LocalMemory.Allocate1D<int>(StackSize);
        int sp = 0;
        stack[sp++] = 0;
        while (sp > 0)
        {
            int k = stack[--sp];
            int count = ni[k * I + 1];
            if (count == 0) continue;
            int o = k * D;
            double rx = px - nd[o + 5], ry = py - nd[o + 6], rz = pz - nd[o + 7];
            double d = Math.Sqrt(rx * rx + ry * ry + rz * rz);
            if (d >= 2 * nd[o + 3] * prm.InvTheta + nd[o + 17])
            {
                double r2 = d * d, ir3 = 1 / (r2 * d), ir5 = ir3 / r2, ir7 = ir5 / r2;
                double qq = nd[o + 4], dpx = nd[o + 8], dpy = nd[o + 9], dpz = nd[o + 10];
                double qxx = nd[o + 11], qyy = nd[o + 12], qzz = nd[o + 13], qxy = nd[o + 14], qxz = nd[o + 15], qyz = nd[o + 16];
                double pr = dpx * rx + dpy * ry + dpz * rz;
                double qrx = qxx * rx + qxy * ry + qxz * rz, qry = qxy * rx + qyy * ry + qyz * rz, qrz = qxz * rx + qyz * ry + qzz * rz;
                double rqr = rx * qrx + ry * qry + rz * qrz;
                double s = qq * ir3 + 3 * pr * ir5 + 2.5 * rqr * ir7;
                ex += s * rx - ir3 * dpx - ir5 * qrx;
                ey += s * ry - ir3 * dpy - ir5 * qry;
                ez += s * rz - ir3 * dpz - ir5 * qrz;
                continue;
            }
            int child0 = ni[k * I + 2];
            if (child0 < 0)
            {
                int first = ni[k * I];
                for (int a = 0; a < count; a++)
                {
                    int j = order[first + a];
                    if (j == me) continue;
                    double sx = px - src[j * 3], sy = py - src[j * 3 + 1], sz = pz - src[j * 3 + 2];
                    double r2 = sx * sx + sy * sy + sz * sz + prm.E2;
                    if (r2 == 0) continue;
                    double w = q[j] / (r2 * Math.Sqrt(r2));
                    ex += w * sx; ey += w * sy; ez += w * sz;
                }
                continue;
            }
            for (int c = 7; c >= 0; c--) stack[sp++] = child0 + c;
        }
        eo[i * 3] = prm.K * ex; eo[i * 3 + 1] = prm.K * ey; eo[i * 3 + 2] = prm.K * ez;
    }

    private static void Ensure<T>(Accelerator acc, ref MemoryBuffer1D<T, Stride1D.Dense>? b, long length) where T : unmanaged
    {
        if (b is not null && b.Length >= length) return;
        b?.Dispose();
        b = acc.Allocate1D<T>(Math.Max(length, 1));
    }

    /// <summary>
    /// 木 tree (作り終えたもの、Direct でないこと) の場を点 points の場所で求め e に書く。self[k] は点 k が木の何番の電荷か (−1 なら外の点)。
    /// srcX・srcQ は木を作った電荷の位置と量。
    /// </summary>
    public void Fields(CoulombTree tree, Vec3d[] srcX, double[] srcQ, Vec3d[] points, int[] self, int count, Vec3d[] e)
    {
        int n = tree.Count;
        int nodes = tree.Flatten(ref _hnd, ref _hni, ref _horder);
        if (nodes == 0 || count == 0) return;
        if (_hp.Length < 3 * count) { _hp = new double[3 * count]; _he = new double[3 * count]; }
        if (_hs.Length < 3 * n) _hs = new double[3 * n];
        for (int k = 0; k < count; k++) { _hp[3 * k] = points[k].X; _hp[3 * k + 1] = points[k].Y; _hp[3 * k + 2] = points[k].Z; }
        for (int k = 0; k < n; k++) { _hs[3 * k] = srcX[k].X; _hs[3 * k + 1] = srcX[k].Y; _hs[3 * k + 2] = srcX[k].Z; }
        Ensure(_accel, ref _pts, 3L * count); Ensure(_accel, ref _e, 3L * count); Ensure(_accel, ref _self, count);
        Ensure(_accel, ref _src, 3L * n); Ensure(_accel, ref _q, n); Ensure(_accel, ref _order, n);
        Ensure(_accel, ref _nd, (long)nodes * CoulombTree.NodeDoubles); Ensure(_accel, ref _ni, (long)nodes * CoulombTree.NodeInts);
        ArrayView<double> vp = _pts!.View.SubView(0, 3L * count), ve = _e!.View.SubView(0, 3L * count), vs = _src!.View.SubView(0, 3L * n),
            vq = _q!.View.SubView(0, n), vnd = _nd!.View.SubView(0, (long)nodes * CoulombTree.NodeDoubles);
        ArrayView<int> vself = _self!.View.SubView(0, count), vo = _order!.View.SubView(0, n), vni = _ni!.View.SubView(0, (long)nodes * CoulombTree.NodeInts);
        vp.CopyFromCPU(new ReadOnlySpan<double>(_hp, 0, 3 * count));
        vself.CopyFromCPU(new ReadOnlySpan<int>(self, 0, count));
        vs.CopyFromCPU(new ReadOnlySpan<double>(_hs, 0, 3 * n));
        vq.CopyFromCPU(new ReadOnlySpan<double>(srcQ, 0, n));
        vo.CopyFromCPU(new ReadOnlySpan<int>(_horder, 0, n));
        vnd.CopyFromCPU(new ReadOnlySpan<double>(_hnd, 0, nodes * CoulombTree.NodeDoubles));
        vni.CopyFromCPU(new ReadOnlySpan<int>(_hni, 0, nodes * CoulombTree.NodeInts));
        _kernel(count, vp, vself, vs, vq, vnd, vni, vo, ve, new Params { InvTheta = 1 / tree.Theta, E2 = tree.Softening * tree.Softening, K = tree.K });
        _accel.Synchronize();
        ve.CopyToCPU(new Span<double>(_he, 0, 3 * count));
        for (int k = 0; k < count; k++) e[k] = new Vec3d(_he[3 * k], _he[3 * k + 1], _he[3 * k + 2]);
    }

    public void Dispose()
    {
        _pts?.Dispose(); _src?.Dispose(); _q?.Dispose(); _nd?.Dispose(); _e?.Dispose(); _self?.Dispose(); _ni?.Dispose(); _order?.Dispose();
    }
}
