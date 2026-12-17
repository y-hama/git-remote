using Env3D.Core.Mathematics;
using ILGPU;
using ILGPU.Runtime;

namespace Env3D.Physics.Classical.Orbits;

/// <summary>
/// 万有引力の直接総和を GPU で求める (設計 06 §3、O(N²)、倍精度)。1 スレッドが 1 つの質点の加速度を、j の順に足す
/// (CPU の DirectGravity と同じ順なので、結果は丸めの違い程度で一致し、何度回しても同じ)。位置エネルギーは CPU で求める。
/// </summary>
public sealed class GpuDirectGravity : IAccelerationField, IDisposable
{
    private readonly Accelerator _accel;
    private readonly Action<Index1D, ArrayView<double>, ArrayView<double>, ArrayView<double>, double, double> _kernel;
    private MemoryBuffer1D<double, Stride1D.Dense>? _x, _m, _a;
    private double[] _hx = [], _ha = [];

    public GpuDirectGravity(Accelerator accel, double g = DirectGravity.Newton, double softening = 0)
    {
        _accel = accel; G = g; Softening = softening;
        _kernel = accel.LoadAutoGroupedStreamKernel<Index1D, ArrayView<double>, ArrayView<double>, ArrayView<double>, double, double>(Kernel);
    }

    public double G { get; }
    public double Softening { get; }

    private static void Kernel(Index1D i, ArrayView<double> x, ArrayView<double> m, ArrayView<double> a, double g, double e2)
    {
        int n = (int)m.Length;
        double xi = x[i * 3], yi = x[i * 3 + 1], zi = x[i * 3 + 2];
        double ax = 0, ay = 0, az = 0;
        for (int j = 0; j < n; j++)
        {
            if (j == i) continue;
            double dx = x[j * 3] - xi, dy = x[j * 3 + 1] - yi, dz = x[j * 3 + 2] - zi;
            double r2 = dx * dx + dy * dy + dz * dz + e2;
            double s = m[j] / (r2 * Math.Sqrt(r2));
            ax += s * dx; ay += s * dy; az += s * dz;
        }
        a[i * 3] = g * ax; a[i * 3 + 1] = g * ay; a[i * 3 + 2] = g * az;
    }

    public void Accelerations(Particles p, Vec3d[] a)
    {
        int n = p.Count;
        if (n == 0) return;
        if (_m is null || _m.Length != n)
        {
            _x?.Dispose(); _m?.Dispose(); _a?.Dispose();
            _x = _accel.Allocate1D<double>(3L * n); _m = _accel.Allocate1D<double>(n); _a = _accel.Allocate1D<double>(3L * n);
            _hx = new double[3 * n]; _ha = new double[3 * n];
        }
        for (int i = 0; i < n; i++) { _hx[3 * i] = p.X[i].X; _hx[3 * i + 1] = p.X[i].Y; _hx[3 * i + 2] = p.X[i].Z; }
        MemoryBuffer1D<double, Stride1D.Dense> bx = _x!, bm = _m!, ba = _a!;
        bx.CopyFromCPU(_hx);
        bm.CopyFromCPU(p.M);
        _kernel(n, bx.View, bm.View, ba.View, G, Softening * Softening);
        _accel.Synchronize();
        ba.CopyToCPU(_ha);
        for (int i = 0; i < n; i++) a[i] = new Vec3d(_ha[3 * i], _ha[3 * i + 1], _ha[3 * i + 2]);
    }

    public double Potential(Particles p) => new DirectGravity(G, Softening).Potential(p);

    public void Dispose()
    {
        _x?.Dispose(); _m?.Dispose(); _a?.Dispose();
    }
}
