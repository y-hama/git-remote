using System.Numerics;
using ILGPU.Runtime;
using UniPhys.Core;
using UniPhys.Physics.Fields;

namespace UniPhys.Physics.Validation;

/// <summary>電磁場の検証に使うシーン。単位は c = ε₀ = μ₀ = 1。</summary>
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

    /// <summary>なめらかに 1 へ近づく、強さの変化。</summary>
    private static double Rise(double t, double width) => t >= width ? 1 : (1 - Math.Cos(Math.PI * t / width)) / 2;

    /// <summary>Maxwell 方程式で、±1 の電荷を置いて電波が去った後に、片方が受ける力 ÷ クーロンの法則。</summary>
    /// <param name="apart">2つの電荷の距離（格子の数）。</param>
    public static double Coulomb(Accelerator accelerator, int apart = 16, int size = 60)
    {
        var grid = new FieldGrid(size, size, size, 1, Free);
        var (middle, from, to) = (size / 2, (size - apart) / 2, (size + apart) / 2);
        using var solver = new MaxwellSolver(accelerator, grid, currents: [.. Enumerable.Range(from, apart).Select(x => new FieldCurrent(0, grid.Index(x, middle, middle), 1))]);
        const double width = 40;
        solver.Step((int)(3 * size / solver.TimeStep), t => t < width ? Math.PI / (2 * width) * Math.Sin(Math.PI * t / width) : 0);
        var electric = solver.Read().Electric;
        // 電荷をはさむ2つの辺の電場を平均すると、その電荷自身が作る電場は打ち消し合う。
        return -(electric[grid.Index(to - 1, middle, middle)] + electric[grid.Index(to, middle, middle)]) / 2 * (4 * Math.PI * apart * apart);
    }

    /// <summary>Maxwell 方程式で、正方形の輪に一定の電流を流し続けた時の、中心の磁場 ÷ ビオ–サバールの法則。</summary>
    public static double SquareLoop(Accelerator accelerator, int size = 60, int side = 15)
    {
        var grid = new FieldGrid(size, size, size, 1, Free);
        var (low, high, z) = ((size - side) / 2, (size - side) / 2 + side, size / 2);
        var wire = Enumerable.Range(low, side).SelectMany(i => (FieldCurrent[])[new(0, grid.Index(i, low, z), 1), new(1, grid.Index(high, i, z), 1), new(0, grid.Index(i, high, z), -1), new(1, grid.Index(low, i, z), -1)]);
        using var solver = new MaxwellSolver(accelerator, grid, currents: [.. wire]);
        solver.Step((int)(3 * size / solver.TimeStep), t => Rise(t, 60));
        return solver.Read().Magnetic[2 * grid.Count + grid.Index(low + side / 2, low + side / 2, z)] / (2 * Math.Sqrt(2) / (Math.PI * side));
    }

    /// <summary>輪の電流の磁場と、軸の上の厳密解との差の最大の割合。輪は斜めに置く。</summary>
    public static double LoopAxis()
    {
        var loop = new CurrentLoop(new(0.1, -0.2, 0.3), new Vector3D(1, 2, 3).Normalized(), 0.05);
        // 軸からわずかに外れた点で測り、楕円積分の式そのものを確かめる。
        var aside = Vector3D.Cross(loop.Normal, Vector3D.UnitX).Normalized() * (loop.Radius * 1e-3);
        return Enumerable.Range(-20, 41).Select(i => i * 0.01).Max(z =>
            Math.Abs(Vector3D.Dot(loop.Magnetic(loop.Center + loop.Normal * z + aside), loop.Normal) / (Electromagnetism.Permeability * 0.05 * 0.05 / (2 * Math.Pow(0.05 * 0.05 + z * z, 1.5))) - 1));
    }

    /// <summary>輪を通り抜ける小さな磁石が起こす電圧の、厳密解との差の最大 ÷ 電圧の最大。</summary>
    public static double Faraday()
    {
        // 直径 4 mm、長さ 4 mm、磁化 1 T の磁石を、半径 5 cm の輪に 2 m/s で通す。
        const double size = 0.002, radius = 0.05, speed = 2, dt = 1e-4;
        var magnet = Magnet(size, 2 * size, 1 / Electromagnetism.Permeability, 8);
        var coil = new CurrentLoop(Vector3D.Zero, Vector3D.UnitZ, radius);
        double Flux(double t) => magnet.Sum(m => coil.Flux(m with { Center = m.Center + new Vector3D(0, 0, speed * t) }));
        var moment = Math.PI * size * size * 2 * size / Electromagnetism.Permeability;
        // 抵抗の大きな回路の電流から、電圧を求める。
        var circuit = new Circuits([1e6], [0]);
        double[,] self = { { coil.SelfOfWire(0.0005) } };
        var (worst, largest, before) = (0.0, 0.0, Flux(-0.1));
        for (var t = -0.1; t < 0.1; t += dt)
        {
            var after = Flux(t + dt);
            var voltage = circuit.Step((self, [before]), (self, [after]), dt)[0] * 1e6;
            before = after;
            var z = speed * (t + dt / 2);
            var exact = 1.5 * Electromagnetism.Permeability * moment * radius * radius * z * speed / Math.Pow(radius * radius + z * z, 2.5);
            // 電流は1刻みごとに入れ替わるので、刻みの真ん中の値で比べる。
            (worst, largest) = (Math.Max(worst, Math.Abs(voltage - exact)), Math.Max(largest, Math.Abs(exact)));
        }
        return worst / largest;
    }

    /// <summary>軸の向きに一様に磁化した円柱の磁石を、側面を流れる電流の輪で表す。</summary>
    /// <param name="magnetization">磁化 [A/m]。</param>
    public static CurrentLoop[] Magnet(double radius, double length, double magnetization, int loops) =>
        [.. Enumerable.Range(0, loops).Select(i => new CurrentLoop(new(0, 0, length * ((i + 0.5) / loops - 0.5)), Vector3D.UnitZ, radius, magnetization * length / loops))];

    /// <summary>銅の輪を通って落ちる磁石の、エネルギーの収支のずれ ÷ 出た熱と、輪が無い時より遅くなった割合。</summary>
    public static (double Energy, double Slower) FallingMagnet(double dt = 1e-4)
    {
        // 直径 1 cm、長さ 1 cm、磁化 1.2 T の磁石を、半径 7 mm、太さ 2 mm の銅の輪に落とす。
        var magnet = Magnet(0.005, 0.01, 1.2 / Electromagnetism.Permeability, 8);
        var ring = new CurrentLoop(Vector3D.Zero, Vector3D.UnitZ, 0.007);
        const double mass = 7500 * Math.PI * 0.005 * 0.005 * 0.01, gravity = 9.80665;
        double[,] self = { { ring.SelfOfWire(0.001) } };
        var circuit = new Circuits([1.68e-8 * 2 * Math.PI * 0.007 / (Math.PI * 1e-6)], [0]);
        double Flux(double z) => magnet.Sum(m => ring.Flux(m with { Center = m.Center + new Vector3D(0, 0, z) }));
        double Force(double z) => magnet.Sum(m => (m with { Center = m.Center + new Vector3D(0, 0, z) }).Push(ring).Force.Z);
        const double start = 0.03, end = -0.03;
        var (height, speed, time, flux) = (start, 0.0, 0.0, Flux(start));
        while (height > end)
        {
            // 動きと電流を、刻みの真ん中の値でそろえる。
            var (next, faster, now) = (height, speed, flux);
            var kept = circuit.Current[0];
            var middle = kept;
            for (var i = 0; i < 4; i++)
            {
                faster = speed + dt * (middle * Force((height + next) / 2) / mass - gravity);
                next = height + dt * (speed + faster) / 2;
                now = Flux(next);
                var r = 1.68e-8 * 2 * Math.PI * 0.007 / (Math.PI * 1e-6);
                middle = kept + (flux - now - dt * r * kept) / (2 * (self[0, 0] + dt * r / 2));
            }
            circuit.Step((self, [flux]), (self, [now]), dt);
            (height, speed, flux, time) = (next, faster, now, time + dt);
        }
        var lost = mass * (gravity * (start - height) - speed * speed / 2) - circuit.Energy(self);
        return (lost / circuit.Heat - 1, time / Math.Sqrt(2 * (start - height) / gravity) - 1);
    }

    /// <summary>磁場の中で回る粒子の、軌道の半径と周期 ÷ 厳密解。速さは光速の speed 倍。</summary>
    public static (double Radius, double Period) Cyclotron(double speed, int steps = 100)
    {
        const double mass = 9.1093837139e-31, charge = -1.602176634e-19, field = 0.01;
        var (v, gamma) = (speed * Electromagnetism.LightSpeed, 1 / Math.Sqrt(1 - speed * speed));
        var (radius, period) = (gamma * mass * v / (-charge * field), 2 * Math.PI * gamma * mass / (-charge * field));
        var particle = ChargedParticle.Moving(Vector3D.Zero, new(v, 0, 0), mass, charge);
        var (low, high, turned, last, previous) = (0.0, 0.0, 0, 0.0, 0.0);
        var dt = period / steps;
        for (var i = 1; i <= 10 * steps + steps / 2; i++)
        {
            particle = particle.Step(_ => (Vector3D.Zero, new(0, 0, field)), dt);
            (low, high) = (Math.Min(low, particle.Position.Y), Math.Max(high, particle.Position.Y));
            if (previous < 0 && particle.Position.X >= 0)
                (turned, last) = (turned + 1, dt * (i - particle.Position.X / (particle.Position.X - previous)));
            previous = particle.Position.X;
        }
        return ((high - low) / 2 / radius, last / turned / period);
    }

    /// <summary>直交する電場と磁場の中で、止まっていた粒子が流れる速さ ÷ E/B。</summary>
    public static double Drift()
    {
        const double mass = 9.1093837139e-31, charge = 1.602176634e-19;
        var particle = ChargedParticle.Moving(Vector3D.Zero, Vector3D.Zero, mass, charge);
        var dt = 2 * Math.PI * mass / (charge * 0.01) / 100;
        for (var i = 0; i < 1000; i++)
            particle = particle.Step(_ => (new(0, 1000, 0), new(0, 0, 0.01)), dt);
        return particle.Position.X / (1000 * dt) / 1e5;
    }
}
