using System.Numerics;
using UniPhys.Compute;
using ILGPU;
using ILGPU.Algorithms;
using ILGPU.Runtime;
using UniPhys.Core;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// 温度のむらによる、固体の伸びと応力。熱が広がる時間に比べて、弾性波はすぐに物体を横切る。
/// その極限では、いつも力がつり合っているので、∇·σ = 0 を直接解く。変形は小さいとする（線形弾性）。
/// </summary>
/// <remarks>
/// 格子の角の動きを未知数とする有限要素法で、対角成分で割った共役勾配法を使う。体積の変化は格子の平均で表し、縮みにくい物でも硬くなりすぎないようにする。
/// 境目のある格子は、物が占める割合だけ硬いとみなす。値は、ヤング率と格子の幅を1とする。
/// </remarks>
public sealed class ThermalStress<T, TReal> : IDisposable where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
{
    private const int CpuBlockSize = 256;
    /// <summary>格子の角の数と、力の成分の数。</summary>
    private const int Corners = 8, Rows = 24;

    private readonly Accelerator accelerator;
    private readonly int blockSize, blocks;
    private readonly StressGrid grid;
    private readonly HeatGrid domain;
    private readonly ElasticMaterial material;
    private readonly double expansion, tolerance, length;
    private readonly double[] fill;
    /// <summary>角の動き（24個）から、格子の平均のひずみ（xx、yy、zz、xy、yz、zx）を求める表。</summary>
    private readonly double[,] mean;
    private readonly MemoryBuffer1D<T, Stride1D.Dense> stiffness, share, sums;
    private readonly MemoryBuffer1D<Vec3<T>, Stride1D.Dense> answer, residual, direction, image, weight;
    private readonly Action<Index1D, int, StressGrid, ArrayView<T>, ArrayView<T>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<T>> apply;
    private readonly Action<Index1D, int, T, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<T>> descend;
    private readonly Action<Index1D, int, T, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>> aim;

    /// <param name="fill">格子ごとの、物が占める割合。</param>
    /// <param name="expansion">線膨張率 [1/K]。</param>
    /// <param name="hold">格子の角の位置から、x、y、z の動きを留めるか（1 なら留める）。無ければ、どこも留めない。</param>
    /// <param name="tolerance">連立方程式を解く時に許す、残りの割合。</param>
    public ThermalStress(Accelerator accelerator, HeatGrid grid, double[] fill, ElasticMaterial material, double expansion, Func<Vector3D, Vector3D>? hold = null, double tolerance = 1e-5)
    {
        (this.accelerator, domain, this.fill, this.material, this.expansion, this.tolerance) = (accelerator, grid, fill, material, expansion, tolerance);
        this.grid = new() { X = grid.X, Y = grid.Y, Z = grid.Z };
        length = Math.Cbrt(grid.Cell.X * grid.Cell.Y * grid.Cell.Z);
        var (made, average) = Element(grid.Cell * (1 / length), material.Poisson);
        mean = average;
        var nodes = (grid.X + 1) * (grid.Y + 1) * (grid.Z + 1);
        blockSize = accelerator.AcceleratorType == AcceleratorType.CPU ? CpuBlockSize : 1;
        blocks = (nodes + blockSize - 1) / blockSize;
        var diagonal = new double[nodes * 3];
        for (var c = 0; c < grid.Cells; c++)
            for (var a = 0; a < Corners; a++)
                for (var k = 0; k < 3; k++)
                    diagonal[3 * Node(c, a) + k] += fill[c] * made[(3 * a + k) * Rows + 3 * a + k];
        stiffness = accelerator.Allocate1D(Array.ConvertAll(made, TReal.From));
        share = accelerator.Allocate1D(Array.ConvertAll(fill, TReal.From));
        sums = accelerator.AllocateZeroed<T>(blocks);
        // 物に触れない角と、留めた向きは、重みを 0 にして動かさない。
        weight = accelerator.Allocate1D(Enumerable.Range(0, nodes).Select(n =>
        {
            var free = hold?.Invoke(grid.At(new(n % (grid.X + 1), n / (grid.X + 1) % (grid.Y + 1), n / ((grid.X + 1) * (grid.Y + 1))))) ?? Vector3D.Zero;
            T One(int k, double held) => held > 0 || diagonal[3 * n + k] <= 0 ? T.Zero : TReal.From(1 / diagonal[3 * n + k]);
            return new Vec3<T>(One(0, free.X), One(1, free.Y), One(2, free.Z));
        }).ToArray());
        MemoryBuffer1D<Vec3<T>, Stride1D.Dense> Empty()
        {
            var buffer = accelerator.AllocateZeroed<Vec3<T>>(nodes);
            buffer.MemSetToZero();
            return buffer;
        }
        (answer, residual, direction, image) = (Empty(), Empty(), Empty(), Empty());
        apply = accelerator.LoadKernel<int, StressGrid, ArrayView<T>, ArrayView<T>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<T>>(ApplyBlock);
        descend = accelerator.LoadKernel<int, T, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<T>>(DescendBlock);
        aim = accelerator.LoadKernel<int, T, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>, ArrayView<Vec3<T>>>(AimBlock);
        Stresses = new Matrix[grid.Cells];
        Moves = new Vector3D[nodes];
    }

    /// <summary>格子ごとの応力 [Pa]。引っ張りを正とする。</summary>
    public Matrix[] Stresses { get; private set; }
    /// <summary>格子の角ごとの動き [m]。全体の移動と回転を含む。</summary>
    public Vector3D[] Moves { get; private set; }
    private Vector3D[]? before;
    /// <summary>前に解いた時の、繰り返しの回数。</summary>
    public int Iterations { get; private set; }
    /// <summary>反復の上限に達し、目標まで解けなかった回数。</summary>
    public long Unfinished { get; private set; }

    /// <summary>格子ごとの、力のかかっていない時からの温度の差 [K] で、伸びと応力を求め直す。前の2回の答えをまっすぐ延ばした所から始めるので、温度が滑らかに変わる間は速い。</summary>
    public void Solve(IReadOnlyList<double> warmer)
    {
        // 自由に伸びた時のひずみを、打ち消すのに要る応力。
        var pull = expansion / (1 - 2 * material.Poisson);
        var force = new Vector3D[Moves.Length];
        for (var c = 0; c < domain.Cells; c++)
            for (var a = 0; a < Corners && fill[c] > 0; a++)
                force[Node(c, a)] += new Vector3D(mean[0, 3 * a], mean[1, 3 * a + 1], mean[2, 3 * a + 2]) * (pull * warmer[c] * fill[c]);
        residual.CopyFromCPU(Array.ConvertAll(force, f => new Vec3<T>(TReal.From(f.X), TReal.From(f.Y), TReal.From(f.Z))));
        answer.CopyFromCPU([.. Moves.Zip(before ?? Moves, (now, old) => (2 * now - old) * (1 / length)).Select(v => new Vec3<T>(TReal.From(v.X), TReal.From(v.Y), TReal.From(v.Z)))]);
        // 初めの1回は、延ばす元が無い。
        before = Iterations > 0 ? Moves : null;
        // 目標は、動きが 0 の時の残りから測る。
        Descend(T.Zero);
        var goal = Sum() * tolerance * tolerance;
        apply(blocks, blockSize, grid, stiffness.View, share.View, weight.View, answer.View, image.View, sums.View);
        direction.MemSetToZero();
        Descend(T.One);
        var rate = Sum();
        aim(blocks, blockSize, T.Zero, weight.View, residual.View, direction.View);
        var most = 20 * (domain.X + domain.Y + domain.Z);
        for (Iterations = 0; Iterations < most && rate > goal; Iterations++)
        {
            apply(blocks, blockSize, grid, stiffness.View, share.View, weight.View, direction.View, image.View, sums.View);
            var curve = Sum();
            // 丸めの範囲まで解けた。
            if (!(curve > 0))
                break;
            Descend(TReal.From(rate / curve));
            var now = Sum();
            aim(blocks, blockSize, TReal.From(now / rate), weight.View, residual.View, direction.View);
            rate = now;
        }
        if (Iterations == most && rate > goal)
            Unfinished++;
        Moves = Array.ConvertAll(answer.GetAsArray1D(), v => new Vector3D(TReal.ToDouble(v.X), TReal.ToDouble(v.Y), TReal.ToDouble(v.Z)) * length);
        var (shear, lambda) = (material.Shear, material.Lambda);
        var stresses = new Matrix[domain.Cells];
        Parallel.For(0, domain.Cells, c =>
        {
            if (fill[c] <= 0)
                return;
            Span<double> strain = stackalloc double[6];
            for (var a = 0; a < Corners; a++)
            {
                var v = Moves[Node(c, a)] * (1 / length);
                for (var s = 0; s < 6; s++)
                    strain[s] += mean[s, 3 * a] * v.X + mean[s, 3 * a + 1] * v.Y + mean[s, 3 * a + 2] * v.Z;
            }
            var even = lambda * (strain[0] + strain[1] + strain[2]) - material.Young * pull * warmer[c];
            stresses[c] = new(2 * shear * strain[0] + even, 2 * shear * strain[1] + even, 2 * shear * strain[2] + even, shear * strain[3], shear * strain[4], shear * strain[5]);
        });
        Stresses = stresses;
    }

    /// <summary>全体の移動と回転を除いて、最も大きく動いた角の動き [m]。</summary>
    public double Bend()
    {
        var used = weight.GetAsArray1D();
        var (count, middle, shift) = (0, Vector3D.Zero, Vector3D.Zero);
        for (var n = 0; n < Moves.Length; n++)
            if (used[n].X != T.Zero || used[n].Y != T.Zero || used[n].Z != T.Zero)
                (count, middle, shift) = (count + 1, middle + Place(n), shift + Moves[n]);
        (middle, shift) = (middle * (1.0 / count), shift * (1.0 / count));
        var (inertia, turning) = (default(Matrix), Vector3D.Zero);
        for (var n = 0; n < Moves.Length; n++)
            if (used[n].X != T.Zero || used[n].Y != T.Zero || used[n].Z != T.Zero)
                (inertia, turning) = (inertia + Matrix.Inertia(Place(n) - middle, 1, 0), turning + Vector3D.Cross(Place(n) - middle, Moves[n] - shift));
        var turn = inertia.Inverse() * turning;
        var most = 0.0;
        for (var n = 0; n < Moves.Length; n++)
            if (used[n].X != T.Zero || used[n].Y != T.Zero || used[n].Z != T.Zero)
                most = Math.Max(most, (Moves[n] - shift - Vector3D.Cross(turn, Place(n) - middle)).Length);
        return most;
    }

    /// <summary>形を変えようとする応力（ミーゼスの相当応力）[Pa] の、最も大きい値。物が半分に満たない格子は、値が粗いので除く。</summary>
    public double Highest() => Stresses.Where((_, c) => fill[c] >= 0.5).Select(Equivalent).DefaultIfEmpty(0).Max();

    public static double Equivalent(Matrix s) => Math.Sqrt((Square(s.XX - s.YY) + Square(s.YY - s.ZZ) + Square(s.ZZ - s.XX)) / 2 + 3 * (Square(s.XY) + Square(s.YZ) + Square(s.ZX)));

    public void Dispose()
    {
        foreach (var b in new[] { stiffness, share, sums })
            b.Dispose();
        foreach (var b in new[] { answer, residual, direction, image, weight })
            b.Dispose();
    }

    private static double Square(double x) => x * x;
    private double Sum() => sums.GetAsArray1D().Sum(TReal.ToDouble);
    private void Descend(T step) => descend(blocks, blockSize, step, weight.View, direction.View, image.View, answer.View, residual.View, sums.View);
    private Vector3D Place(int n) => domain.At(new(n % (domain.X + 1), n / (domain.X + 1) % (domain.Y + 1), n / ((domain.X + 1) * (domain.Y + 1))));
    private int Node(int cell, int corner) => grid.Node(cell % domain.X + (corner & 1), cell / domain.X % domain.Y + (corner >> 1 & 1), cell / (domain.X * domain.Y) + (corner >> 2));

    /// <summary>物で満ちた格子1つの、角の動きから力を求める表と、平均のひずみを求める表。</summary>
    private static (double[] Stiffness, double[,] Mean) Element(Vector3D cell, double poisson)
    {
        double[] size = [cell.X, cell.Y, cell.Z];
        double[,] Strain(double[] at)
        {
            var b = new double[6, Rows];
            for (var a = 0; a < Corners; a++)
            {
                var slope = new double[3];
                for (var k = 0; k < 3; k++)
                {
                    slope[k] = (a >> k & 1) * 2 - 1;
                    for (var j = 0; j < 3; j++)
                        slope[k] *= j == k ? 1 / size[k] : (a >> j & 1) == 1 ? at[j] : 1 - at[j];
                }
                (b[0, 3 * a], b[1, 3 * a + 1], b[2, 3 * a + 2]) = (slope[0], slope[1], slope[2]);
                (b[3, 3 * a], b[3, 3 * a + 1]) = (slope[1], slope[0]);
                (b[4, 3 * a + 1], b[4, 3 * a + 2]) = (slope[2], slope[1]);
                (b[5, 3 * a], b[5, 3 * a + 2]) = (slope[2], slope[0]);
            }
            return b;
        }
        var mean = Strain([0.5, 0.5, 0.5]);
        var (shear, lambda) = (0.5 / (1 + poisson), poisson / ((1 + poisson) * (1 - 2 * poisson)));
        var made = new double[Rows * Rows];
        for (var g = 0; g < Corners; g++)
        {
            var b = Strain([.. Enumerable.Range(0, 3).Select(k => 0.5 + ((g >> k & 1) - 0.5) / Math.Sqrt(3))]);
            for (var j = 0; j < Rows; j++)
            {
                // 体積の変化を、格子の平均の値に置き換える。
                var swell = (mean[0, j] + mean[1, j] + mean[2, j] - b[0, j] - b[1, j] - b[2, j]) / 3;
                for (var s = 0; s < 3; s++)
                    b[s, j] += swell;
            }
            for (var i = 0; i < Rows; i++)
                for (var j = 0; j < Rows; j++)
                {
                    var sum = lambda * (b[0, i] + b[1, i] + b[2, i]) * (b[0, j] + b[1, j] + b[2, j]);
                    for (var s = 0; s < 6; s++)
                        sum += (s < 3 ? 2 : 1) * shear * b[s, i] * b[s, j];
                    made[i * Rows + j] += sum / Corners * size[0] * size[1] * size[2];
                }
        }
        return (made, mean);
    }

    /// <summary>角ごとに、周りの8つの格子から受ける力を集める。</summary>
    private static void ApplyBlock(Index1D block, int size, StressGrid grid, ArrayView<T> stiffness, ArrayView<T> share, ArrayView<Vec3<T>> weight, ArrayView<Vec3<T>> direction, ArrayView<Vec3<T>> image, ArrayView<T> sums)
    {
        var (end, sum) = (XMath.Min((block + 1) * size, direction.IntLength), T.Zero);
        for (var n = block * size; n < end; n++)
        {
            var (x, y, z) = (n % (grid.X + 1), n / (grid.X + 1) % (grid.Y + 1), n / ((grid.X + 1) * (grid.Y + 1)));
            var force = default(Vec3<T>);
            for (var own = 0; own < Corners; own++)
            {
                var (cx, cy, cz) = (x - (own & 1), y - (own >> 1 & 1), z - (own >> 2));
                if (cx < 0 || cy < 0 || cz < 0 || cx >= grid.X || cy >= grid.Y || cz >= grid.Z)
                    continue;
                var part = share[(cz * grid.Y + cy) * grid.X + cx];
                if (part <= T.Zero)
                    continue;
                var made = default(Vec3<T>);
                for (var a = 0; a < Corners; a++)
                {
                    var v = direction[grid.Node(cx + (a & 1), cy + (a >> 1 & 1), cz + (a >> 2))];
                    var k = 3 * own * Rows + 3 * a;
                    made.X += stiffness[k] * v.X + stiffness[k + 1] * v.Y + stiffness[k + 2] * v.Z;
                    made.Y += stiffness[k + Rows] * v.X + stiffness[k + Rows + 1] * v.Y + stiffness[k + Rows + 2] * v.Z;
                    made.Z += stiffness[k + 2 * Rows] * v.X + stiffness[k + 2 * Rows + 1] * v.Y + stiffness[k + 2 * Rows + 2] * v.Z;
                }
                force += made * part;
            }
            image[n] = force;
            sum += Vec3<T>.Dot(force, direction[n]);
        }
        sums[block] = sum;
    }

    private static void DescendBlock(Index1D block, int size, T step, ArrayView<Vec3<T>> weight, ArrayView<Vec3<T>> direction, ArrayView<Vec3<T>> image, ArrayView<Vec3<T>> answer, ArrayView<Vec3<T>> residual, ArrayView<T> sums)
    {
        var (end, sum) = (XMath.Min((block + 1) * size, answer.IntLength), T.Zero);
        for (var i = block * size; i < end; i++)
        {
            answer[i] += direction[i] * step;
            var rest = residual[i] - image[i] * step;
            residual[i] = rest;
            var w = weight[i];
            sum += rest.X * rest.X * w.X + rest.Y * rest.Y * w.Y + rest.Z * rest.Z * w.Z;
        }
        sums[block] = sum;
    }

    private static void AimBlock(Index1D block, int size, T keep, ArrayView<Vec3<T>> weight, ArrayView<Vec3<T>> residual, ArrayView<Vec3<T>> direction)
    {
        var end = XMath.Min((block + 1) * size, direction.IntLength);
        for (var i = block * size; i < end; i++)
        {
            var (r, w) = (residual[i], weight[i]);
            direction[i] = new Vec3<T>(r.X * w.X, r.Y * w.Y, r.Z * w.Z) + direction[i] * keep;
        }
    }
}

/// <summary>格子の数。角は、各方向に1つ多い。</summary>
public struct StressGrid
{
    public int X, Y, Z;

    public readonly int Node(int x, int y, int z) => (z * (Y + 1) + y) * (X + 1) + x;
}
