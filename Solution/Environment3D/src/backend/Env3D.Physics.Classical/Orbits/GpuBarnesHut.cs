using Env3D.Core.Mathematics;
using ILGPU;
using ILGPU.Runtime;

namespace Env3D.Physics.Classical.Orbits;

/// <summary>
/// Barnes-Hut 木による万有引力の GPU 版 (設計 06 §3、S06-T11)。木は CPU の BarnesHut と同じ手順で作り (O(N log N)、決定的)、
/// 時間のかかる木の辿り (各質点 O(log N)) を GPU で 1 スレッド 1 質点で行う。辿る順・開く条件・足す順は CPU 版と同じなので、
/// 結果は丸めの違い程度で一致し、何度回しても同じ。位置エネルギーは CPU 版で求める (監視の間隔でだけ使うため)。
/// </summary>
public sealed class GpuBarnesHut : IAccelerationField, IDisposable
{
    /// <summary>辿るときのスタックの大きさ。深さ 60 まで 1 段で 7 つずつ積むので 7 × 60 + 1 で足りる。</summary>
    private const int StackSize = 448;

    private readonly Accelerator _accel;
    private readonly BarnesHut _cpu;
    private readonly Action<Index1D, ArrayView<double>, ArrayView<double>, ArrayView<double>, ArrayView<int>, ArrayView<int>, ArrayView<double>, Params> _kernel;
    private MemoryBuffer1D<double, Stride1D.Dense>? _x, _m, _a, _nd;
    private MemoryBuffer1D<int, Stride1D.Dense>? _ni, _order;
    private double[] _hx = [], _ha = [], _hnd = [];
    private int[] _hni = [], _horder = [];

    public GpuBarnesHut(Accelerator accel, double g = DirectGravity.Newton, double theta = 0.3, double softening = 0)
    {
        _accel = accel;
        _cpu = new BarnesHut(g, theta, softening);
        _kernel = accel.LoadAutoGroupedStreamKernel<Index1D, ArrayView<double>, ArrayView<double>, ArrayView<double>, ArrayView<int>, ArrayView<int>, ArrayView<double>, Params>(Kernel);
    }

    public double G => _cpu.G;
    public double Theta => _cpu.Theta;
    public double Softening => _cpu.Softening;

    public struct Params
    {
        public double G, InvTheta, E2;
    }

    private static void Kernel(Index1D i, ArrayView<double> x, ArrayView<double> m, ArrayView<double> nd, ArrayView<int> ni, ArrayView<int> order,
        ArrayView<double> a, Params prm)
    {
        const int D = BarnesHut.NodeDoubles, I = BarnesHut.NodeInts;
        double px = x[i * 3], py = x[i * 3 + 1], pz = x[i * 3 + 2];
        double ax = 0, ay = 0, az = 0;
        var stack = LocalMemory.Allocate1D<int>(StackSize);
        int sp = 0;
        stack[sp++] = 0;
        while (sp > 0)
        {
            int k = stack[--sp];
            int count = ni[k * I + 1];
            if (count == 0) continue;
            int o = k * D;
            double half = nd[o + 3];
            double dx = px - nd[o + 5], dy = py - nd[o + 6], dz = pz - nd[o + 7];
            double d2 = dx * dx + dy * dy + dz * dz;
            bool inside = Math.Abs(px - nd[o]) <= half && Math.Abs(py - nd[o + 1]) <= half && Math.Abs(pz - nd[o + 2]) <= half;
            double lim = 2 * half * prm.InvTheta + nd[o + 14];
            if (inside || d2 < lim * lim)
            {
                int child0 = ni[k * I + 2];
                if (child0 >= 0)
                {
                    for (int c = 7; c >= 0; c--) stack[sp++] = child0 + c;
                    continue;
                }
                int first = ni[k * I];
                for (int q = 0; q < count; q++)
                {
                    int j = order[first + q];
                    if (j == i) continue;
                    double rx = x[j * 3] - px, ry = x[j * 3 + 1] - py, rz = x[j * 3 + 2] - pz;
                    double r2 = rx * rx + ry * ry + rz * rz + prm.E2, r = Math.Sqrt(r2);
                    double w = m[j] / (r2 * r);
                    ax += w * rx; ay += w * ry; az += w * rz;
                }
                continue;
            }
            double mass = nd[o + 4];
            double qxx = nd[o + 8], qyy = nd[o + 9], qzz = nd[o + 10], qxy = nd[o + 11], qxz = nd[o + 12], qyz = nd[o + 13];
            double dd = Math.Sqrt(d2), inv = 1 / dd, inv2 = inv * inv, inv3 = inv2 * inv, inv5 = inv3 * inv2, inv7 = inv5 * inv2;
            double qrx = qxx * dx + qxy * dy + qxz * dz;
            double qry = qxy * dx + qyy * dy + qyz * dz;
            double qrz = qxz * dx + qyz * dy + qzz * dz;
            double rqr = dx * qrx + dy * qry + dz * qrz;
            ax += -mass * dx * inv3 + qrx * inv5 - 2.5 * rqr * dx * inv7;
            ay += -mass * dy * inv3 + qry * inv5 - 2.5 * rqr * dy * inv7;
            az += -mass * dz * inv3 + qrz * inv5 - 2.5 * rqr * dz * inv7;
        }
        a[i * 3] = prm.G * ax; a[i * 3 + 1] = prm.G * ay; a[i * 3 + 2] = prm.G * az;
    }

    private static void Ensure<T>(Accelerator acc, ref MemoryBuffer1D<T, Stride1D.Dense>? b, long length) where T : unmanaged
    {
        if (b is not null && b.Length >= length) return;
        b?.Dispose();
        b = acc.Allocate1D<T>(Math.Max(length, 1));
    }

    /// <summary>木を作るのにかかった時間と、GPU での辿りにかかった時間 (直近、秒)。性能の確認用。</summary>
    public (double Build, double Traverse) LastTimes { get; private set; }

    public void Accelerations(Particles p, Vec3d[] a)
    {
        int n = p.Count;
        if (n == 0) return;
        var sw = System.Diagnostics.Stopwatch.StartNew();
        int nodes = _cpu.BuildFlat(p, ref _hnd, ref _hni, ref _horder);
        double build = sw.Elapsed.TotalSeconds;
        if (_hx.Length != 3 * n) { _hx = new double[3 * n]; _ha = new double[3 * n]; }
        for (int i = 0; i < n; i++) { _hx[3 * i] = p.X[i].X; _hx[3 * i + 1] = p.X[i].Y; _hx[3 * i + 2] = p.X[i].Z; }
        Ensure(_accel, ref _x, 3L * n); Ensure(_accel, ref _a, 3L * n); Ensure(_accel, ref _m, n);
        Ensure(_accel, ref _nd, (long)nodes * BarnesHut.NodeDoubles); Ensure(_accel, ref _ni, (long)nodes * BarnesHut.NodeInts); Ensure(_accel, ref _order, n);
        ArrayView<double> vx = _x!.View.SubView(0, 3L * n), va = _a!.View.SubView(0, 3L * n), vm = _m!.View.SubView(0, n);
        ArrayView<double> vnd = _nd!.View.SubView(0, (long)nodes * BarnesHut.NodeDoubles);
        ArrayView<int> vni = _ni!.View.SubView(0, (long)nodes * BarnesHut.NodeInts), vo = _order!.View.SubView(0, n);
        vx.CopyFromCPU(_hx);
        vm.CopyFromCPU(p.M);
        vnd.CopyFromCPU(new ReadOnlySpan<double>(_hnd, 0, nodes * BarnesHut.NodeDoubles));
        vni.CopyFromCPU(new ReadOnlySpan<int>(_hni, 0, nodes * BarnesHut.NodeInts));
        vo.CopyFromCPU(_horder);
        _kernel(n, vx, vm, vnd, vni, vo, va, new Params { G = G, InvTheta = 1 / Theta, E2 = Softening * Softening });
        _accel.Synchronize();
        va.CopyToCPU(_ha);
        for (int i = 0; i < n; i++) a[i] = new Vec3d(_ha[3 * i], _ha[3 * i + 1], _ha[3 * i + 2]);
        LastTimes = (build, sw.Elapsed.TotalSeconds - build);
    }

    public double Potential(Particles p) => _cpu.Potential(p);

    public void Dispose()
    {
        _x?.Dispose(); _m?.Dispose(); _a?.Dispose(); _nd?.Dispose(); _ni?.Dispose(); _order?.Dispose();
    }
}
