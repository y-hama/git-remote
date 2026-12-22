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
    public double Energy => Kinetic + Potential + Interaction;
    /// <summary>化学ポテンシャル。粒子を1つ加えるのに要るエネルギー。</summary>
    public double Chemical => (Kinetic + Potential + 2 * Interaction) / Norm;
}

/// <summary>
/// Gross–Pitaevskii 方程式 iψ' = [−½∇² + V + g|ψ|²]ψ を解く。g = 0 なら1粒子の Schrödinger 方程式になる。
/// ポテンシャルと運動の項を交互に厳密に解く（分割演算子法、2次）。運動の項は、フーリエ変換した波で解く。
/// </summary>
public sealed class WaveSolver : IDisposable
{
    private readonly Accelerator accelerator;
    private readonly WaveGrid grid;
    private readonly double strength;
    private readonly MemoryBuffer1D<Wave, Stride1D.Dense> wave, spare, twiddles;
    private readonly MemoryBuffer1D<float, Stride1D.Dense> potential;
    private readonly Action<Index1D, int, ArrayView<Wave>, ArrayView<float>, float, float, float> turn;
    private readonly Action<Index1D, int, ArrayView<Wave>, Shape, float, float> move;
    private readonly Action<Index1D, Line, ArrayView<Wave>, ArrayView<Wave>, ArrayView<Wave>> transform;
    private readonly int blockSize, blocks;

    /// <param name="potential">外から与えるポテンシャル V。</param>
    /// <param name="strength">粒子どうしの相互作用の強さ g。</param>
    public WaveSolver(Accelerator accelerator, WaveGrid grid, Func<Vector3D, Complex> start, Func<Vector3D, double> potential, double strength = 0)
    {
        if (new[] { grid.X, grid.Y, grid.Z }.Any(n => !BitOperations.IsPow2(n)))
            throw new ArgumentException("格子の数は2の累乗にする。");
        (this.accelerator, this.grid, this.strength) = (accelerator, grid, strength);
        blockSize = accelerator.AcceleratorType == AcceleratorType.CPU ? 1024 : 1;
        blocks = (grid.Count + blockSize - 1) / blockSize;
        wave = accelerator.Allocate1D([.. Enumerable.Range(0, grid.Count).Select(i => Wave.From(start(grid.Position(i))))]);
        spare = accelerator.Allocate1D<Wave>(grid.Count);
        this.potential = accelerator.Allocate1D([.. Enumerable.Range(0, grid.Count).Select(i => (float)potential(grid.Position(i)))]);
        // 長さ longest の変換の回転因子。短い軸では飛び飛びに使う。
        var longest = Math.Max(grid.X, Math.Max(grid.Y, grid.Z));
        twiddles = accelerator.Allocate1D([.. Enumerable.Range(0, longest).Select(i => Wave.From(Complex.FromPolarCoordinates(1, -2 * Math.PI * i / longest)))]);
        turn = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, ArrayView<Wave>, ArrayView<float>, float, float, float>(Turn);
        move = accelerator.LoadAutoGroupedStreamKernel<Index1D, int, ArrayView<Wave>, Shape, float, float>(Move);
        transform = accelerator.LoadAutoGroupedStreamKernel<Index1D, Line, ArrayView<Wave>, ArrayView<Wave>, ArrayView<Wave>>(Transform);
    }

    public WaveGrid Grid => grid;

    /// <summary>時間 dt を steps 回進める。</summary>
    public void Step(double dt, int steps = 1) => Advance(0, dt, steps);

    /// <summary>
    /// 虚時間を進める。エネルギーの高い成分ほど速く消えるので、粒子の数を保ちながら繰り返すと基底状態に近づく。
    /// </summary>
    public void Relax(double dt, int steps, double norm)
    {
        for (var i = 0; i < steps; i++)
        {
            Advance(dt, 0, 1);
            var now = Read();
            Scale(now, Math.Sqrt(norm / Norm(now)));
        }
    }

    /// <summary>波動関数の値。並びは X、Y、Z の順に速く変わる。</summary>
    public Complex[] Read()
    {
        accelerator.Synchronize();
        return Array.ConvertAll(wave.GetAsArray1D(), w => new Complex(w.Re, w.Im));
    }

    public void Write(IReadOnlyList<Complex> values) => wave.CopyFromCPU([.. values.Select(Wave.From)]);

    public WaveTotals Totals()
    {
        var (now, v) = (Read(), potential.GetAsArray1D());
        double norm = 0, outside = 0, inside = 0;
        for (var i = 0; i < now.Length; i++)
        {
            var density = now[i].Real * now[i].Real + now[i].Imaginary * now[i].Imaginary;
            (norm, outside, inside) = (norm + density, outside + density * v[i], inside + density * density);
        }
        Forward();
        accelerator.Synchronize();
        var waves = wave.GetAsArray1D();
        double kinetic = 0;
        for (var i = 0; i < waves.Length; i++)
        {
            var k = Number(i);
            kinetic += ((double)waves[i].Re * waves[i].Re + (double)waves[i].Im * waves[i].Im) * Vector3D.Dot(k, k) / 2;
        }
        Write(now);
        return new(norm * grid.Cell, kinetic * grid.Cell / grid.Count, outside * grid.Cell, inside * strength / 2 * grid.Cell);
    }

    public void Dispose()
    {
        foreach (var b in (IDisposable[])[wave, spare, twiddles, potential])
            b.Dispose();
    }

    private double Norm(Complex[] values) => values.Sum(c => c.Real * c.Real + c.Imaginary * c.Imaginary) * grid.Cell;

    private void Scale(Complex[] values, double factor) => Write([.. values.Select(v => v * factor)]);

    /// <summary>格子の番号に対応する波数。</summary>
    private Vector3D Number(int index)
    {
        double Of(int i, int n, double h) => 2 * Math.PI * (i < n / 2 ? i : i - n) / (n * h);
        return new(Of(index % grid.X, grid.X, grid.Spacing.X), Of(index / grid.X % grid.Y, grid.Y, grid.Spacing.Y), Of(index / (grid.X * grid.Y), grid.Z, grid.Spacing.Z));
    }

    private void Advance(double fade, double dt, int steps)
    {
        var shape = new Shape
        {
            X = grid.X, Y = grid.Y, Z = grid.Z,
            Kx = (float)(2 * Math.PI / (grid.X * grid.Spacing.X)), Ky = (float)(2 * Math.PI / (grid.Y * grid.Spacing.Y)), Kz = (float)(2 * Math.PI / (grid.Z * grid.Spacing.Z)), Scale = 1f / grid.Count,
        };
        var g = (float)strength;
        // 続けて進める時は、隣り合う半分ずつのポテンシャルの項を1回にまとめる。その間 |ψ|² は変わらないので、結果は同じになる。
        turn(blocks, blockSize, wave.View, potential.View, g, (float)(fade / 2), (float)(dt / 2));
        for (var i = 0; i < steps; i++)
        {
            Forward();
            move(blocks, blockSize, wave.View, shape, (float)fade, (float)dt);
            Backward();
            var part = i == steps - 1 ? 0.5 : 1;
            turn(blocks, blockSize, wave.View, potential.View, g, (float)(fade * part), (float)(dt * part));
        }
        accelerator.Synchronize();
    }

    private void Forward() => Apply(0);
    private void Backward() => Apply(1);

    private void Apply(int inverse)
    {
        foreach (var (length, stride, lines) in ((int, int, int)[])[(grid.X, 1, grid.Y * grid.Z), (grid.Y, grid.X, grid.X * grid.Z), (grid.Z, grid.X * grid.Y, grid.X * grid.Y)])
            if (length > 1)
                transform(lines, new() { Length = length, Stride = stride, Inverse = inverse }, wave.View, spare.View, twiddles.View);
    }

    /// <summary>ポテンシャルの項。exp(−fade·E − i·dt·E) をかける。</summary>
    private static void Turn(Index1D block, int width, ArrayView<Wave> wave, ArrayView<float> potential, float strength, float fade, float dt)
    {
        var end = XMath.Min((block + 1) * width, wave.IntLength);
        for (int i = block * width; i < end; i++)
        {
            var w = wave[i];
            var energy = potential[i] + strength * (w.Re * w.Re + w.Im * w.Im);
            var (size, angle) = (XMath.Exp(-fade * energy), -dt * energy);
            wave[i] = w * new Wave(size * XMath.Cos(angle), size * XMath.Sin(angle));
        }
    }

    /// <summary>運動の項。波数 k の波に exp(−(fade + i·dt)·k²/2) をかける。</summary>
    private static void Move(Index1D block, int width, ArrayView<Wave> wave, Shape s, float fade, float dt)
    {
        var end = XMath.Min((block + 1) * width, wave.IntLength);
        for (int i = block * width; i < end; i++)
        {
            var (x, y, z) = (i % s.X, i / s.X % s.Y, i / (s.X * s.Y));
            var kx = (x < s.X / 2 ? x : x - s.X) * s.Kx;
            var ky = (y < s.Y / 2 ? y : y - s.Y) * s.Ky;
            var kz = (z < s.Z / 2 ? z : z - s.Z) * s.Kz;
            var energy = 0.5f * (kx * kx + ky * ky + kz * kz);
            var (size, angle) = (XMath.Exp(-fade * energy) * s.Scale, -dt * energy);
            wave[i] *= new Wave(size * XMath.Cos(angle), size * XMath.Sin(angle));
        }
    }

    /// <summary>1本の並びの高速フーリエ変換（Stockham の方法。並べ替えが要らない）。逆変換の 1/N は Move でかける。</summary>
    private static void Transform(Index1D line, Line s, ArrayView<Wave> wave, ArrayView<Wave> spare, ArrayView<Wave> twiddles)
    {
        int first = s.Stride == 1 ? line * s.Length : line / s.Stride * (s.Stride * s.Length) + line % s.Stride;
        var step = twiddles.IntLength / s.Length;
        var forth = true;
        var half = s.Length / 2;
        for (var done = 1; done < s.Length; done *= 2)
        {
            // done 個ずつの変換を2つ合わせ、2倍の長さの変換にする。
            for (var j = 0; j < half; j++)
            {
                var k = j & (done - 1);
                var t = twiddles[k * (half / done) * step];
                if (s.Inverse != 0)
                    t.Im = -t.Im;
                var a = forth ? wave[first + j * s.Stride] : spare[first + j * s.Stride];
                var b = (forth ? wave[first + (j + half) * s.Stride] : spare[first + (j + half) * s.Stride]) * t;
                var to = (j - k) * 2 + k;
                if (forth)
                    (spare[first + to * s.Stride], spare[first + (to + done) * s.Stride]) = (a + b, a - b);
                else
                    (wave[first + to * s.Stride], wave[first + (to + done) * s.Stride]) = (a + b, a - b);
            }
            forth = !forth;
        }
        if (!forth)
            for (var j = 0; j < s.Length; j++)
                wave[first + j * s.Stride] = spare[first + j * s.Stride];
    }

    public struct Shape
    {
        public int X, Y, Z;
        public float Kx, Ky, Kz, Scale;
    }

    public struct Line
    {
        public int Length, Stride, Inverse;
    }
}

/// <summary>複素数。</summary>
public struct Wave(float re, float im)
{
    public float Re = re, Im = im;

    public static Wave operator +(Wave a, Wave b) => new(a.Re + b.Re, a.Im + b.Im);
    public static Wave operator -(Wave a, Wave b) => new(a.Re - b.Re, a.Im - b.Im);
    public static Wave operator *(Wave a, Wave b) => new(a.Re * b.Re - a.Im * b.Im, a.Re * b.Im + a.Im * b.Re);
    public static Wave From(Complex c) => new((float)c.Real, (float)c.Imaginary);
}
