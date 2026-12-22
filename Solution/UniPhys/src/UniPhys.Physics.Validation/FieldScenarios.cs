using System.Numerics;
using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Validation;

/// <summary>電磁場の検証に使う場面。単位は c = ε₀ = μ₀ = 1。</summary>
public static class FieldScenarios
{
    private static readonly (FieldEdge, FieldEdge, FieldEdge) Closed = (FieldEdge.Conductor, FieldEdge.Conductor, FieldEdge.Conductor);
    private static readonly (FieldEdge, FieldEdge, FieldEdge) Free = (FieldEdge.Open, FieldEdge.Open, FieldEdge.Open);
    private static readonly (FieldEdge, FieldEdge, FieldEdge) Along = (FieldEdge.Open, FieldEdge.Periodic, FieldEdge.Periodic);

    /// <summary>金属の箱の中で響く、最も低い振動の振動数 ÷ 厳密解。</summary>
    public static double Cavity(Accelerator accelerator, int cells = 24, int cycles = 10)
    {
        var grid = new FieldGrid(cells, cells / 2, cells * 3 / 4, 1.0 / cells, Closed);
        double Shape(int axis, Vector3D p) => axis == 1 ? Math.Sin(Math.PI * p.X) * Math.Sin(Math.PI * p.Z / 0.75) : 0;
        using var solver = new MaxwellSolver(accelerator, grid, start: Shape);
        var exact = Math.PI * Math.Sqrt(1 + 1 / (0.75 * 0.75));
        // 初めの半刻みのずれが残らないよう、0 を横切る時刻の間隔から求める。
        var (last, first, crossed, previous) = (0.0, double.NaN, 0, 1.0);
        while (crossed <= 2 * cycles)
        {
            solver.Step();
            var now = solver.Read().Electric[grid.Count + grid.Index(cells / 2, cells / 4, cells * 3 / 8)];
            if (now * previous < 0)
            {
                last = solver.Time - solver.TimeStep * now / (now - previous);
                first = double.IsNaN(first) ? last : first;
                crossed++;
            }
            previous = now;
        }
        return Math.PI * (crossed - 1) / (last - first) / exact;
    }

    /// <summary>振動する双極子が放射する電力 ÷ ラーモアの公式と、向きによる強さの、sin²θ からのずれの最大（最も強い向きとの比）。</summary>
    public static (double Power, double Pattern) Dipole(Accelerator accelerator, int wavelength = 20, int size = 60)
    {
        var grid = new FieldGrid(size, size, size + 1, 1, Free);
        var (middle, half, omega) = (size / 2, size / 2 - MaxwellSolver.Layer - 4, 2 * Math.PI / wavelength);
        using var solver = new MaxwellSolver(accelerator, grid, currents: [new(2, grid.Index(middle, middle, middle), 1)]);
        // 波が端まで届き、立ち上がりの乱れが抜けるまで待つ。
        double Current(double t) => Math.Sin(omega * t) * Math.Min(1, t / (3 * wavelength));
        var period = (int)Math.Round(wavelength / solver.TimeStep);
        solver.Step(6 * period, Current);
        var center = grid.ElectricPoint(2, middle, middle, middle);
        var flow = new Dictionary<(int Axis, int X, int Y, int Z), double>();
        const int samples = 12;
        for (var i = 0; i < samples; i++)
        {
            // 波の周期を等分した時刻に最も近い所で測る。
            solver.Step((int)Math.Round((i + 1) * wavelength / solver.TimeStep / samples) - (int)Math.Round(i * wavelength / solver.TimeStep / samples), Current);
            var state = solver.Read();
            for (var axis = 0; axis < 3; axis++)
                foreach (var side in (int[])[-1, 1])
                    for (var u = -half; u < half; u++)
                        for (var v = -half; v < half; v++)
                        {
                            var at = new int[3];
                            (at[axis], at[(axis + 1) % 3], at[(axis + 2) % 3]) = (middle + side * half, middle + u, middle + v);
                            var key = (axis, at[0], at[1], at[2]);
                            flow[key] = flow.GetValueOrDefault(key) + side * Poynting(grid, state, axis, at[0], at[1], at[2]) / samples;
                        }
        }
        // 電流 × 長さ = 1 の双極子が放射する電力の平均。
        var larmor = omega * omega / (12 * Math.PI);
        var strongest = 3 * larmor / (8 * Math.PI * half * half);
        var pattern = 0.0;
        foreach (var ((axis, x, y, z), value) in flow)
        {
            // 格子の面の中央。
            var p = new Vector3D(x + 0.5, y + 0.5, z + 0.5) - 0.5 * (axis switch { 0 => new Vector3D(1, 0, 0), 1 => new(0, 1, 0), _ => new(0, 0, 1) }) - center;
            var r = p.Length;
            var toward = Math.Abs(axis switch { 0 => p.X, 1 => p.Y, _ => p.Z }) / r;
            pattern = Math.Max(pattern, Math.Abs(value - 3 * larmor / (8 * Math.PI * r * r) * (1 - p.Z * p.Z / (r * r)) * toward) / strongest);
        }
        return (flow.Values.Sum() / larmor, pattern);
    }

    /// <summary>格子の面 (x, y, z) を axis の正の向きに通り抜けるエネルギーの流れ E×B。真空の中だけで使える。</summary>
    public static double Poynting(FieldGrid grid, FieldState state, int axis, int x, int y, int z)
    {
        var (u, v, n) = ((axis + 1) % 3, (axis + 2) % 3, grid.Count);
        int At(int du, int dv, int back) => grid.Index(
            x + (u == 0 ? du : 0) + (v == 0 ? dv : 0) - (axis == 0 ? back : 0),
            y + (u == 1 ? du : 0) + (v == 1 ? dv : 0) - (axis == 1 ? back : 0),
            z + (u == 2 ? du : 0) + (v == 2 ? dv : 0) - (axis == 2 ? back : 0));
        // 電場の u 成分は面の v 側の2辺に、磁場の v 成分は同じ辺をはさむ前後の面にある。
        double total = 0;
        for (var k = 0; k < 2; k++)
        {
            total += state.Electric[u * n + At(0, k, 0)] * (state.Magnetic[v * n + At(0, k, 0)] + state.Magnetic[v * n + At(0, k, 1)]) / 4;
            total -= state.Electric[v * n + At(k, 0, 0)] * (state.Magnetic[u * n + At(k, 0, 0)] + state.Magnetic[u * n + At(k, 0, 1)]) / 4;
        }
        return total;
    }

    /// <summary>金属の箱の中で、誘電体と導体のそばに電流を流した時の、エネルギーの収支のずれ ÷ した仕事と、置いた電荷のずれ ÷ 電荷。</summary>
    public static (double Energy, double Charge, double Heat) Balance(Accelerator accelerator, int size = 20, int steps = 1000)
    {
        var grid = new FieldGrid(size, size, size, 1, Closed);
        FieldMatter Matter(Vector3D p) => p.X > size * 0.6 ? new(4, 1, 0.05) : p.Y > size * 0.7 ? new(2, 3) : new(1);
        var (from, to, q) = (size / 4, size / 2, size / 3);
        using var solver = new MaxwellSolver(accelerator, grid, Matter, [.. Enumerable.Range(from, to - from).Select(x => new FieldCurrent(0, grid.Index(x, q, q), 1))]);
        // 両端に ±1 の電荷を残す、なめらかな電流。
        const double width = 6;
        solver.Step(steps, t => Math.Exp(-Math.Pow((t - 5 * width) / width, 2)) / (width * Math.Sqrt(Math.PI)));
        var state = solver.Read();
        var worst = 0.0;
        for (var z = 1; z < size; z++)
            for (var y = 1; y < size; y++)
                for (var x = 1; x < size * 0.6 - 1; x++)
                    worst = Math.Max(worst, Math.Abs(solver.Charge(state.Electric, x, y, z) - (y == q && z == q ? (x == to ? 1 : x == from ? -1 : 0) : 0)));
        return ((state.Energy + state.Heat) / solver.Work - 1, worst, state.Heat / solver.Work);
    }

    /// <summary>x の向きに進む波を、面電流で起こす線。物質の無い場合との差も測れるように、時刻ごとの電場（y の成分）を返す。</summary>
    private static double[][] Line(Accelerator accelerator, int count, int source, int[] watched, int steps, Func<double, double> current, Func<Vector3D, FieldMatter>? matter = null)
    {
        var grid = new FieldGrid(count, 1, 1, 1, Along);
        using var solver = new MaxwellSolver(accelerator, grid, matter, [new(1, source, 1)]);
        var values = watched.Select(_ => new double[steps]).ToArray();
        for (var i = 0; i < steps; i++)
        {
            solver.Step(1, current);
            var e = solver.Read().Electric;
            for (var k = 0; k < watched.Length; k++)
                values[k][i] = e[count + watched[k]];
        }
        return values;
    }

    private static Func<double, double> Pulse(double width) => t => Math.Exp(-Math.Pow((t - 5 * width) / width, 2));

    /// <summary>領域の端から戻ってきた波の振幅 ÷ 当たった波の振幅。</summary>
    public static double Echo(Accelerator accelerator, double width = 10)
    {
        var steps = 400;
        var small = Line(accelerator, 80, 30, [40], steps, Pulse(width))[0];
        var large = Line(accelerator, 1080, 530, [540], steps, Pulse(width))[0];
        return small.Zip(large, (a, b) => Math.Abs(a - b)).Max() / large.Max(Math.Abs);
    }

    /// <summary>屈折率 index の板に波が垂直に当たる時の、反射した割合と透過した割合の、厳密解との差の最大。最も短い波長は、板の厚さと同じ。</summary>
    /// <param name="fineness">板の中での、最も短い波長あたりの格子の数。</param>
    public static (double Reflected, double Passed) Slab(Accelerator accelerator, int fineness = 40, double index = 2)
    {
        var thick = (int)(fineness * index);
        var (source, front, steps) = (60, 60 + 5 * thick, 150 * thick);
        int[] watched = [source + thick, front + 2 * thick];
        var count = front + 3 * thick + MaxwellSolver.Layer;
        var pulse = Pulse(0.3 * thick);
        var free = Line(accelerator, count, source, watched, steps, pulse);
        var slab = Line(accelerator, count, source, watched, steps, pulse, p => p.X > front && p.X < front + thick ? new(index * index) : new(1));
        var dt = 0.95;
        double reflected = 0, passed = 0;
        for (double wavelength = thick; wavelength <= 5 * thick; wavelength *= 1.05)
        {
            var k = 2 * Math.PI / wavelength;
            Complex Wave(IEnumerable<double> values) => values.Select((v, i) => v * Complex.FromPolarCoordinates(1, k * i * dt)).Aggregate(Complex.Zero, (a, b) => a + b);
            var back = Math.Pow((Wave(slab[0].Zip(free[0], (a, b) => a - b)) / Wave(free[0])).Magnitude, 2);
            var through = Math.Pow((Wave(slab[1]) / Wave(free[1])).Magnitude, 2);
            // 板の面で何度も跳ね返る波を、すべて足した値。
            var exact = 1 / (1 + Math.Pow((index * index - 1) / (2 * index) * Math.Sin(index * k * thick), 2));
            (reflected, passed) = (Math.Max(reflected, Math.Abs(back - (1 - exact))), Math.Max(passed, Math.Abs(through - exact)));
        }
        return (reflected, passed);
    }

    /// <summary>導体の中で電場が 1/e になる深さ ÷ 厳密解。</summary>
    /// <param name="depth">良い導体とみなした時の表皮深さ √(2/ωσ)（格子の数）。</param>
    public static double SkinDepth(Accelerator accelerator, double depth = 8, double period = 400)
    {
        const int face = 40;
        var omega = 2 * Math.PI / period;
        var sigma = 2 / (omega * depth * depth);
        var near = face + 4;
        var far = near + (int)Math.Round(2 * depth);
        var grid = new FieldGrid(face + (int)(12 * depth) + MaxwellSolver.Layer, 1, 1, 1, Along);
        using var solver = new MaxwellSolver(accelerator, grid, p => p.X > face ? new(1, 1, sigma) : new(1), [new(1, 20, 1)]);
        double Current(double t) => Math.Sin(omega * t) * Math.Min(1, t / period);
        solver.Step((int)Math.Round(6 * period / solver.TimeStep), Current);
        Complex a = 0, b = 0;
        var steps = (int)Math.Round(period / solver.TimeStep);
        for (var i = 0; i < steps; i++)
        {
            solver.Step(1, Current);
            var e = solver.Read().Electric;
            var turn = Complex.FromPolarCoordinates(1, omega * solver.Time);
            (a, b) = (a + e[grid.Count + near] * turn, b + e[grid.Count + far] * turn);
        }
        // 波数の虚部が減り方になる。k² = ω² + iωσ。
        var exact = 1 / Complex.Sqrt(new Complex(omega * omega, omega * sigma)).Imaginary;
        return (far - near) / Math.Log(a.Magnitude / b.Magnitude) / exact;
    }
}
