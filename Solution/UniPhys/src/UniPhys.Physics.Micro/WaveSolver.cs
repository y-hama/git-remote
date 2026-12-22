using System.Numerics;
using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Micro;

/// <summary>波動関数を持つ格子。幅は軸ごとに変えられる。原点は箱の中央で、箱の端は反対側とつながる。</summary>
public sealed record WaveGrid(int X, int Y, int Z, Vector3D Spacing)
{
    public int Count => X * Y * Z;
    public double Cell => Spacing.X * Spacing.Y * Spacing.Z;

    public Vector3D Position(int index) => new((index % X - X / 2) * Spacing.X, (index / X % Y - Y / 2) * Spacing.Y, (index / (X * Y) - Z / 2) * Spacing.Z);
}

/// <summary>波動関数の全体の量。単位は ħ = m = 1。</summary>
/// <param name="Norm">|ψ|² の積分。粒子の数。</param>
/// <param name="Interaction">粒子どうしの相互作用のエネルギー (g/2)∫|ψ|⁴。</param>
public readonly record struct WaveTotals(double Norm, double Kinetic, double Potential, double Interaction)
{
    /// <summary>成分ごとの粒子の数、運動エネルギー（回る見方の分を除く）、運動量。</summary>
    public (double Norm, double Kinetic, Vector3D Momentum)[] Parts { get; init; } = [];
    public double Energy => Kinetic + Potential + Interaction;
    /// <summary>化学ポテンシャル。粒子を1つ加えるのに要るエネルギー。</summary>
    public double Chemical => (Kinetic + Potential + 2 * Interaction) / Norm;
}

/// <summary>粒子どうしの相互作用の強さ。2成分の時は、1番目どうし、2番目どうし、違う成分の間。</summary>
public readonly record struct WaveCoupling(double First, double Second = 0, double Between = 0);

/// <summary>
/// Gross–Pitaevskii 方程式 iψ' = [−½∇² + V + g|ψ|²]ψ を解く。g = 0 なら1粒子の Schrödinger 方程式になる。
/// ポテンシャルと運動の項を交互に厳密に解く（分割演算子法、2次）。運動の項は、フーリエ変換した波で解く。
/// </summary>
public sealed class WaveSolver : IDisposable
{
    private readonly Accelerator accelerator;
    private readonly WaveGrid grid;
    private readonly WaveCoupling coupling;
    private readonly double spin;
    private readonly int components;
    private readonly MemoryBuffer1D<Wave, Stride1D.Dense> wave;
    private readonly Fourier fourier;
    private readonly MemoryBuffer1D<float, Stride1D.Dense> potential;
    private readonly Action<Index1D, int, ArrayView<Wave>, ArrayView<float>, Forces, float, float> turn;
    private readonly Action<Index1D, int, ArrayView<Wave>, Shape, float, float> move;
    private readonly Action<Index1D, int, ArrayView<Wave>, float, uint, uint> shake;
    private readonly int blockSize, blocks;
    private uint shaken;

    /// <param name="potential">外から与えるポテンシャル V。</param>
    /// <param name="strength">粒子どうしの相互作用の強さ g。</param>
    /// <param name="spin">Z 軸のまわりに回る容器とともに回る見方をする時の、角速度。エネルギーに −ΩL が加わる。</param>
    public WaveSolver(Accelerator accelerator, WaveGrid grid, Func<Vector3D, Complex> start, Func<Vector3D, double> potential, double strength = 0, double spin = 0)
        : this(accelerator, grid, [start], potential, new(strength), spin)
    {
    }

    /// <param name="starts">成分ごとの初めの波動関数。1つか2つ。</param>
    public WaveSolver(Accelerator accelerator, WaveGrid grid, IReadOnlyList<Func<Vector3D, Complex>> starts, Func<Vector3D, double> potential, WaveCoupling coupling, double spin = 0)
    {
        (this.accelerator, this.grid, this.coupling, this.spin, components) = (accelerator, grid, coupling, spin, starts.Count);
        blockSize = accelerator.AcceleratorType == AcceleratorType.CPU ? 1024 : 1;
        blocks = (grid.Count + blockSize - 1) / blockSize;
        wave = accelerator.Allocate1D([.. from start in starts from i in Enumerable.Range(0, grid.Count) select Wave.From(start(grid.Position(i)))]);
        fourier = new(accelerator, grid.X, grid.Y, grid.Z, components);
        this.potential = accelerator.Allocate1D([.. Enumerable.Range(0, grid.Count).Select(i => (float)potential(grid.Position(i)))]);
        turn = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, ArrayView<Wave>, ArrayView<float>, Forces, float, float>(Turn);
        move = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, ArrayView<Wave>, Shape, float, float>(Move);
        shake = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, ArrayView<Wave>, float, uint, uint>(Shake);
    }

    public WaveGrid Grid => grid;

    /// <summary>時間 dt を steps 回進める。</summary>
    public void Step(double dt, int steps = 1) => Advance(0, dt, steps);

    /// <summary>
    /// 虚時間を進める。エネルギーの高い成分ほど速く消えるので、粒子の数を保ちながら繰り返すと基底状態に近づく。
    /// </summary>
    /// <param name="norms">成分ごとの粒子の数。</param>
    public void Relax(double dt, int steps, params double[] norms)
    {
        var together = components == 1 ? 10 : 1;
        var level = components == 1 ? Totals().Chemical : 0;
        // 粒子の数がほとんど変わらないように化学ポテンシャルを引いておき、数は少しおきにそろえる。
        for (var i = 0; i < steps; i += together)
        {
            Advance(dt, 0, Math.Min(together, steps - i), level);
            var now = Read();
            for (var c = 0; c < components; c++)
            {
                var part = now.AsSpan(c * grid.Count, grid.Count);
                var sum = 0.0;
                foreach (var v in part)
                    sum += v.Real * v.Real + v.Imaginary * v.Imaginary;
                var factor = Math.Sqrt(norms[c] / (sum * grid.Cell));
                if (components == 1)
                    level += Math.Log(factor) / (dt * Math.Min(together, steps - i));
                foreach (ref var v in part)
                    v *= factor;
            }
            Write(now);
        }
    }

    /// <summary>
    /// 温度と化学ポテンシャルが決まった周りとやり取りしながら、時間 dt を steps 回進める（確率的 GPE）。
    /// 減衰と同時にゆらぎを加え、波の成分ごとのエネルギーが温度に合うようにする（揺動散逸定理）。
    /// </summary>
    /// <param name="second">2番目の成分の化学ポテンシャル。省けば1番目と同じ。</param>
    /// <param name="damping">周りとのやり取りの速さ。つり合った後の状態はこの値によらない。</param>
    public void Thermalize(double temperature, double chemical, double damping, double dt, int steps, int seed = 1, double? second = null)
    {
        // ゆらぎを半分ずつ前後に加えると、時間刻みによる誤差が2次になる。
        var size = (float)Math.Sqrt(damping * temperature * dt / 2 / grid.Cell);
        var count = (int)((wave.Length + blockSize - 1) / blockSize);
        for (var i = 0; i < steps; i++)
        {
            shake(count, blockSize, wave.View, size, (uint)seed, shaken++);
            Advance(damping * dt, dt, 1, chemical, second);
            shake(count, blockSize, wave.View, size, (uint)seed, shaken++);
        }
        accelerator.Synchronize();
    }

    /// <summary>波動関数の値。並びは X、Y、Z、成分の順に速く変わる。</summary>
    public Complex[] Read()
    {
        accelerator.Synchronize();
        return Array.ConvertAll(wave.GetAsArray1D(), w => new Complex(w.Re, w.Im));
    }

    /// <summary>成分ごとの粒子の数。</summary>
    public double[] Norms()
    {
        accelerator.Synchronize();
        return [.. wave.GetAsArray1D().Chunk(grid.Count).Select(part => part.Sum(w => (double)w.Re * w.Re + (double)w.Im * w.Im) * grid.Cell)];
    }

    public void Write(IReadOnlyList<Complex> values) => wave.CopyFromCPU([.. values.Select(Wave.From)]);

    public WaveTotals Totals()
    {
        var (now, v) = (Read(), potential.GetAsArray1D());
        double norm = 0, outside = 0, inside = 0;
        for (var i = 0; i < now.Length; i++)
        {
            var density = now[i].Real * now[i].Real + now[i].Imaginary * now[i].Imaginary;
            var second = i >= grid.Count;
            (norm, outside) = (norm + density, outside + density * v[i % grid.Count]);
            inside += (second ? coupling.Second : coupling.First) / 2 * density * density;
            if (second)
                inside += coupling.Between * density * (now[i - grid.Count].Real * now[i - grid.Count].Real + now[i - grid.Count].Imaginary * now[i - grid.Count].Imaginary);
        }
        // 回る見方での −ΩL の分は、軸ごとに変換して求める。
        var turning = spin == 0 ? 0 : Turning(now);
        Transforms(0, 0, 1, 2);
        accelerator.Synchronize();
        var waves = wave.GetAsArray1D();
        var parts = new (double Norm, double Kinetic, Vector3D Momentum)[components];
        for (var i = 0; i < waves.Length; i++)
        {
            var k = Number(i % grid.Count);
            var density = (double)waves[i].Re * waves[i].Re + (double)waves[i].Im * waves[i].Im;
            density *= grid.Cell / grid.Count;
            ref var part = ref parts[i / grid.Count];
            part = (part.Norm + density, part.Kinetic + density * Vector3D.Dot(k, k) / 2, part.Momentum + k * density);
        }
        Write(now);
        return new(norm * grid.Cell, parts.Sum(p => p.Kinetic) + turning, outside * grid.Cell, inside * grid.Cell) { Parts = parts };
    }

    public void Dispose()
    {
        foreach (var b in (IDisposable[])[wave, fourier, potential])
            b.Dispose();
    }

    /// <summary>−Ω⟨L⟩。L = x·k_y − y·k_x。</summary>
    private double Turning(Complex[] now)
    {
        var sum = 0.0;
        foreach (var axis in (int[])[0, 1])
        {
            Transforms(0, axis);
            accelerator.Synchronize();
            var waves = wave.GetAsArray1D();
            for (var i = 0; i < waves.Length; i++)
            {
                var (k, p) = (Number(i % grid.Count), grid.Position(i % grid.Count));
                var density = (double)waves[i].Re * waves[i].Re + (double)waves[i].Im * waves[i].Im;
                sum += axis == 0 ? spin * p.Y * k.X * density / grid.X : -spin * p.X * k.Y * density / grid.Y;
            }
            Write(now);
        }
        return sum * grid.Cell;
    }

    /// <summary>格子の番号に対応する波数。</summary>
    public Vector3D Number(int index)
    {
        double Of(int i, int n, double h) => 2 * Math.PI * (i < (n + 1) / 2 ? i : i - n) / (n * h);
        return new(Of(index % grid.X, grid.X, grid.Spacing.X), Of(index / grid.X % grid.Y, grid.Y, grid.Spacing.Y), Of(index / (grid.X * grid.Y), grid.Z, grid.Spacing.Z));
    }

    private void Advance(double fade, double dt, int steps, double chemical = 0, double? second = null)
    {
        var shape = new Shape
        {
            X = grid.X, Y = grid.Y, Z = grid.Z,
            Kx = (float)(2 * Math.PI / (grid.X * grid.Spacing.X)), Ky = (float)(2 * Math.PI / (grid.Y * grid.Spacing.Y)), Kz = (float)(2 * Math.PI / (grid.Z * grid.Spacing.Z)),
            Hx = (float)(spin * grid.Spacing.X), Hy = (float)(spin * grid.Spacing.Y),
        };
        var g = new Forces { First = (float)coupling.First, Second = (float)coupling.Second, Between = (float)coupling.Between, Chemical = (float)chemical, Other = (float)(second ?? chemical), Components = components };
        // 続けて進める時は、隣り合う半分ずつのポテンシャルの項を1回にまとめる。その間 |ψ|² は変わらないので、結果は同じになる。
        turn(blocks, blockSize, wave.View, potential.View, g, (float)(fade / 2), (float)(dt / 2));
        for (var i = 0; i < steps; i++)
        {
            if (spin == 0)
                Travel(0, 1, 2, 1);
            else
            {
                // x の向きの運動は y の値で、y の向きの運動は x の値で速さが変わるので、1つずつ解く。
                Travel(0, 0, 0, 0.5);
                Travel(1, 1, 1, 1);
                Travel(2, 2, 2, 1);
                Travel(0, 0, 0, 0.5);
            }
            var part = i == steps - 1 ? 0.5 : 1;
            turn(blocks, blockSize, wave.View, potential.View, g, (float)(fade * part), (float)(dt * part));
        }
        accelerator.Synchronize();

        // 軸 a、b、c（同じ軸を並べたら1つ）の運動の項を、時間の part 倍だけ進める。
        void Travel(int a, int b, int c, double part)
        {
            int[] axes = a == b ? [a] : [a, b, c];
            if (axes.All(x => Length(x) == 1))
                return;
            Transforms(0, axes);
            shape.UseX = axes.Contains(0) ? 1f : 0f;
            shape.UseY = axes.Contains(1) ? 1f : 0f;
            shape.UseZ = axes.Contains(2) ? 1f : 0f;
            shape.Scale = 1f / axes.Aggregate(1, (n, x) => n * Length(x));
            move(blocks, blockSize, wave.View, shape, (float)(fade * part), (float)(dt * part));
            Transforms(1, axes);
        }
    }

    private int Length(int axis) => axis == 0 ? grid.X : axis == 1 ? grid.Y : grid.Z;

    private void Transforms(int inverse, params int[] axes) => fourier.Apply(wave.View, inverse == 1, axes);

    /// <summary>ポテンシャルの項。exp(−fade·E − i·dt·E) をかける。</summary>
    private static void Turn(Index1D block, int width, ArrayView<Wave> wave, ArrayView<float> potential, Forces g, float fade, float dt)
    {
        var end = XMath.Min((block + 1) * width, potential.IntLength);
        for (int i = block * width; i < end; i++)
        {
            var w = wave[i];
            var density = w.Re * w.Re + w.Im * w.Im;
            var other = 0f;
            var v = new Wave(0f, 0f);
            if (g.Components > 1)
            {
                v = wave[i + potential.IntLength];
                other = v.Re * v.Re + v.Im * v.Im;
            }
            if (fade > 0f)
            {
                // 減衰がある時は、この操作の間にも密度が変わる。途中の時刻の密度を使い、刻みによる誤差を2次にする。
                var (a, b) = (potential[i] - g.Chemical + g.First * density + g.Between * other, potential[i] - g.Other + g.Second * other + g.Between * density);
                density *= XMath.Exp(-fade * a);
                other *= XMath.Exp(-fade * b);
            }
            if (g.Components > 1)
                wave[i + potential.IntLength] = Turned(v, potential[i] - g.Other + g.Second * other + g.Between * density, fade, dt);
            wave[i] = Turned(w, potential[i] - g.Chemical + g.First * density + g.Between * other, fade, dt);
        }
    }

    /// <summary>実部と虚部に、標準偏差 size の正規分布の乱数を加える。</summary>
    private static void Shake(Index1D block, int width, ArrayView<Wave> wave, float size, uint seed, uint turn)
    {
        var end = XMath.Min((block + 1) * width, wave.IntLength);
        for (int i = block * width; i < end; i++)
        {
            var (a, b) = Dice.Normal(seed, turn, (uint)i);
            wave[i] = new(wave[i].Re + size * a, wave[i].Im + size * b);
        }
    }

    /// <summary>w に exp(−(fade + i·dt)·energy) をかける。</summary>
    /// <remarks>
    /// 同じ波には毎回同じ因子をかけるので、因子を丸めた誤差は打ち消し合わずにたまる。
    /// 1 との差だけをかけて足すと、誤差は w の値ごとに変わり、たまらない。
    /// </remarks>
    private static Wave Turned(Wave w, float energy, float fade, float dt)
    {
        var half = XMath.Sin(-0.5f * dt * energy);
        var change = new Wave(-2f * half * half, XMath.Sin(-dt * energy));
        w += w * change;
        var size = XMath.Exp(-fade * energy);
        return new(size * w.Re, size * w.Im);
    }

    /// <summary>運動の項。波数 k の波に exp(−(fade + i·dt)·k²/2) をかける。</summary>
    private static void Move(Index1D block, int width, ArrayView<Wave> wave, Shape s, float fade, float dt)
    {
        var end = XMath.Min((block + 1) * width, s.X * s.Y * s.Z);
        for (int i = block * width; i < end; i++)
        {
            var (x, y, z) = (i % s.X, i / s.X % s.Y, i / (s.X * s.Y));
            var kx = (x < (s.X + 1) / 2 ? x : x - s.X) * s.Kx;
            var ky = (y < (s.Y + 1) / 2 ? y : y - s.Y) * s.Ky;
            var kz = (z < (s.Z + 1) / 2 ? z : z - s.Z) * s.Kz;
            // 回る見方では、−ΩL = Ωy·k_x − Ωx·k_y が加わる。
            var energy = s.UseX * kx * (0.5f * kx + (y - s.Y / 2) * s.Hy) + s.UseY * ky * (0.5f * ky - (x - s.X / 2) * s.Hx) + s.UseZ * 0.5f * kz * kz;
            for (var j = i; j < wave.IntLength; j += s.X * s.Y * s.Z)
            {
                var w = Turned(wave[j], energy, fade, dt);
                wave[j] = new(w.Re * s.Scale, w.Im * s.Scale);
            }
        }
    }

    public struct Shape
    {
        public int X, Y, Z;
        public float Kx, Ky, Kz, Scale, UseX, UseY, UseZ;
        /// <summary>格子の幅 × 回る速さ。</summary>
        public float Hx, Hy;
    }

    public struct Forces
    {
        public float First, Second, Between, Chemical;
        /// <summary>2番目の成分の化学ポテンシャル。</summary>
        public float Other;
        public int Components;
    }
}
