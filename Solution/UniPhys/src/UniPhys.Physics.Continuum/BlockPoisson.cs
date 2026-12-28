using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// <see cref="BlockGrid"/> の上の、ポアソン方程式 -∇²p = f の解き方。外の面は流束 0。値を与える面は +y の面（水面の代わり）。
/// </summary>
/// <remarks>
/// 面を通る流束の差分で作るので、行列は対称で、格子の間の流束は打ち消し合う。大きさの違う格子が接する面では、
/// 粗い側の値を勾配で面の正面の位置へずらしてから差を取る。ずらす分は右辺に移し、解き直して直す（遅延補正）。
/// 共役勾配法の前処理は、まとまりの段を順に粗くした格子を使う多重格子法。
/// </remarks>
public sealed class BlockPoisson : IDisposable
{
    private const int Block = 256;

    private sealed class Level : IDisposable
    {
        public required BlockGrid Grid;
        public required Sparse A;
        public required MemoryBuffer1D<float, Stride1D.Dense> Diagonal, X, B, R;
        /// <summary>この格子の値を、1段粗い格子の番号へ集める表と、その逆。</summary>
        public Sparse? Restrict, Prolong;
        public void Dispose()
        {
            foreach (var d in new IDisposable?[] { A, Diagonal, X, B, R, Restrict, Prolong })
                d?.Dispose();
        }
    }

    /// <summary>行ごとに、列の番号と値を並べた行列。</summary>
    private sealed class Sparse : IDisposable
    {
        public readonly int Rows;
        public readonly MemoryBuffer1D<int, Stride1D.Dense> Start, Column;
        public readonly MemoryBuffer1D<float, Stride1D.Dense> Value;

        public Sparse(Accelerator accelerator, IReadOnlyList<Dictionary<int, float>> rows)
        {
            Rows = rows.Count;
            var start = new int[Rows + 1];
            for (var i = 0; i < Rows; i++)
                start[i + 1] = start[i] + rows[i].Count;
            var (column, value) = (new int[Math.Max(1, start[Rows])], new float[Math.Max(1, start[Rows])]);
            for (var i = 0; i < Rows; i++)
            {
                var k = start[i];
                foreach (var (c, v) in rows[i])
                    (column[k], value[k++]) = (c, v);
            }
            Start = accelerator.Allocate1D(start);
            Column = accelerator.Allocate1D(column);
            Value = accelerator.Allocate1D(value);
        }

        public void Dispose()
        {
            Start.Dispose();
            Column.Dispose();
            Value.Dispose();
        }
    }

    private readonly Accelerator accelerator;
    private readonly List<Level> levels = [];
    private readonly Sparse correction;
    private readonly List<Face> faces;
    private readonly List<Dictionary<int, float>> gradients;
    private readonly MemoryBuffer1D<float, Stride1D.Dense> x, rhs, given, r, z, d, q, partial;
    private readonly Reduction<float> reduction;
    private readonly Action<Index1D, ArrayView<int>, ArrayView<int>, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>, float, float> apply;
    private readonly Action<Index1D, ArrayView<float>, ArrayView<float>, ArrayView<float>, float> relax;
    private readonly Action<Index1D, ArrayView<float>, ArrayView<float>, float, float> combine;
    private readonly Action<Index1D, ArrayView<float>, ArrayView<float>, ArrayView<float>> dot;

    public BlockGrid Grid { get; }
    /// <summary>直近の <see cref="Solve"/> で、遅延補正を繰り返した回数と、共役勾配法の反復の合計。</summary>
    public (int Corrections, int Iterations) Spent { get; private set; }

    public BlockPoisson(Accelerator accelerator, BlockGrid grid)
    {
        (this.accelerator, Grid) = (accelerator, grid);
        apply = accelerator.LoadAutoGroupedStreamKernel<Index1D, ArrayView<int>, ArrayView<int>, ArrayView<float>, ArrayView<float>, ArrayView<float>, ArrayView<float>, float, float>(ApplyKernel);
        relax = accelerator.LoadAutoGroupedStreamKernel<Index1D, ArrayView<float>, ArrayView<float>, ArrayView<float>, float>(RelaxKernel);
        combine = accelerator.LoadAutoGroupedStreamKernel<Index1D, ArrayView<float>, ArrayView<float>, float, float>(CombineKernel);
        dot = accelerator.LoadAutoGroupedStreamKernel<Index1D, ArrayView<float>, ArrayView<float>, ArrayView<float>>(DotKernel);

        // 段を 0 から順に切り上げた格子を重ねる。
        for (var least = 0; least < BlockGrid.Levels; least++)
        {
            var g = least == 0 ? grid : grid.Coarser(least);
            var rows = Matrix(g);
            var diagonal = rows.Select((row, i) => row[i]).ToArray();
            levels.Add(new()
            {
                Grid = g, A = new(accelerator, rows), Diagonal = accelerator.Allocate1D(diagonal),
                X = accelerator.Allocate1D<float>(g.Cells), B = accelerator.Allocate1D<float>(g.Cells), R = accelerator.Allocate1D<float>(g.Cells),
            });
        }
        for (var l = 0; l + 1 < levels.Count; l++)
        {
            var (fine, coarse) = (levels[l].Grid, levels[l + 1].Grid);
            var (down, up) = (new Dictionary<int, float>[coarse.Cells], new Dictionary<int, float>[fine.Cells]);
            for (var i = 0; i < down.Length; i++)
                down[i] = [];
            var k = 0;
            foreach (var (cx, cy, cz, _) in fine.Each())
            {
                var parent = coarse.Find(cx, cy, cz);
                down[parent][k] = 1;
                up[k++] = new() { [parent] = 1 };
            }
            (levels[l].Restrict, levels[l].Prolong) = (new(accelerator, down), new(accelerator, up));
        }
        var assembled = Assemble(grid);
        (faces, gradients) = (assembled.Faces, assembled.Gradient);
        correction = new(accelerator, assembled.Correction);
        MemoryBuffer1D<float, Stride1D.Dense> New() => accelerator.Allocate1D<float>(grid.Cells);
        (x, rhs, given, r, z, d, q, partial) = (New(), New(), New(), New(), New(), New(), New(), accelerator.Allocate1D<float>((grid.Cells + Block - 1) / Block));
        reduction = new(accelerator);
    }

    /// <summary>面ごとに、向こう側の格子と面積を数える。段の差は 1 までなので、1つの面の向こうは 1個か 4個。</summary>
    private static IEnumerable<(int Cell, int Area, (int X, int Y, int Z, int Size) Other, int Axis, int Way)> Neighbors(BlockGrid g, (int X, int Y, int Z, int Size)[] cells, int i)
    {
        var c = cells[i];
        for (var side = 0; side < 6; side++)
        {
            var (axis, way) = (side / 2, side % 2 * 2 - 1);
            int[] at = [c.X, c.Y, c.Z];
            at[axis] += way > 0 ? c.Size : -1;
            int u = (axis + 1) % 3, v = (axis + 2) % 3;
            var found = g.Find(at[0], at[1], at[2]);
            if (found < 0)
                continue;
            if (cells[found].Size >= c.Size)
            {
                yield return (found, c.Size * c.Size, cells[found], axis, way);
                continue;
            }
            var half = c.Size / 2;
            for (var k = 0; k < 4; k++)
            {
                int[] p = [.. at];
                p[u] += (k & 1) * half;
                p[v] += (k >> 1) * half;
                var n = g.Find(p[0], p[1], p[2]);
                yield return (n, half * half, cells[n], axis, way);
            }
        }
    }

    private static List<Dictionary<int, float>> Matrix(BlockGrid g)
    {
        var cells = g.Each().ToArray();
        var rows = new List<Dictionary<int, float>>(cells.Length);
        for (var i = 0; i < cells.Length; i++)
        {
            var row = new Dictionary<int, float> { [i] = 0 };
            foreach (var (n, area, other, _, _) in Neighbors(g, cells, i))
            {
                var w = 2f * area / (cells[i].Size + other.Size);
                row[i] += w;
                row[n] = row.GetValueOrDefault(n) - w;
            }
            if (OnTop(g, cells[i]))
                row[i] += 2f * cells[i].Size;
            rows.Add(row);
        }
        return rows;
    }

    private static bool OnTop(BlockGrid g, (int X, int Y, int Z, int Size) c) => c.Y + c.Size == g.Y * BlockGrid.Side;

    private static double Middle((int X, int Y, int Z, int Size) c, int axis) => (axis == 0 ? c.X : axis == 1 ? c.Y : c.Z) + c.Size / 2.0;

    /// <summary>格子の間の面と、+y の外の面。Low は軸の負の側、High は正の側の格子の番号（外の面は -1）。</summary>
    public readonly record struct Face(int Low, int High, int Axis, int Area);

    /// <summary>
    /// 面ごとの、p の勾配の重み。大きさの違う格子の間では、粗い側の値を、その勾配で細かい格子の正面へずらしてから差を取る。
    /// ずらす分は、解くために右辺へ移す行列（Correction）にも分けて返す。
    /// </summary>
    private static (List<Face> Faces, List<Dictionary<int, float>> Gradient, List<Dictionary<int, float>> Correction) Assemble(BlockGrid g)
    {
        var cells = g.Each().ToArray();
        var (faces, gradients) = (new List<Face>(), new List<Dictionary<int, float>>());
        var correction = cells.Select(_ => new Dictionary<int, float>()).ToList();

        // 軸 axis の向きの勾配の重み。両側の隣（細かければ平均）の値と位置の差で求める。隣が無い側は、自分を使う。
        Dictionary<int, double> Slope(int i, int axis)
        {
            Span<double> at = stackalloc double[2];
            var found = new[] { new Dictionary<int, double>(), new Dictionary<int, double>() };
            foreach (var group in Neighbors(g, cells, i).Where(f => f.Axis == axis).GroupBy(f => f.Way))
            {
                var side = group.Key > 0 ? 1 : 0;
                var total = group.Sum(f => f.Area);
                foreach (var f in group)
                {
                    found[side][f.Cell] = (double)f.Area / total;
                    at[side] += (double)f.Area / total * Middle(f.Other, axis);
                }
            }
            for (var side = 0; side < 2; side++)
                if (found[side].Count == 0)
                    (found[side][i], at[side]) = (1, Middle(cells[i], axis));
            var span = at[1] - at[0];
            var weights = new Dictionary<int, double>();
            if (span <= 0)
                return weights;
            for (var side = 0; side < 2; side++)
                foreach (var (n, w) in found[side])
                    weights[n] = weights.GetValueOrDefault(n) + (side == 1 ? w : -w) / span;
            return weights;
        }

        var known = new Dictionary<(int, int), Dictionary<int, double>>();
        for (var i = 0; i < cells.Length; i++)
        {
            foreach (var (j, area, other, axis, way) in Neighbors(g, cells, i))
            {
                // 面は1回ずつ数える。大きさが違えば細かい側から、同じなら負の側から。
                if (other.Size < cells[i].Size || other.Size == cells[i].Size && way < 0)
                    continue;
                var (low, high) = way > 0 ? (i, j) : (j, i);
                var distance = (cells[i].Size + other.Size) / 2.0;
                var row = new Dictionary<int, float> { [high] = (float)(1 / distance) };
                row[low] = row.GetValueOrDefault(low) - (float)(1 / distance);
                if (other.Size > cells[i].Size)
                    for (var t = 0; t < 3; t++)
                    {
                        if (t == axis)
                            continue;
                        if (!known.TryGetValue((j, t), out var slope))
                            known[(j, t)] = slope = Slope(j, t);
                        var offset = Middle(cells[i], t) - Middle(other, t);
                        foreach (var (n, share) in slope)
                        {
                            // 粗い側 j の値が p_j + ∇p_j・ずれ になる。way が負なら、j は差の引かれる側。
                            var v = (float)(way * offset * share / distance);
                            row[n] = row.GetValueOrDefault(n) + v;
                            // 行列は -(流れ出る勾配の和)。
                            correction[low][n] = correction[low].GetValueOrDefault(n) - area * v;
                            correction[high][n] = correction[high].GetValueOrDefault(n) + area * v;
                        }
                    }
                faces.Add(new(low, high, axis, area));
                gradients.Add(row);
            }
            if (OnTop(g, cells[i]))
            {
                faces.Add(new(i, -1, 1, cells[i].Size * cells[i].Size));
                gradients.Add(new() { [i] = -2f / cells[i].Size });
            }
        }
        return (faces, gradients, correction);
    }

    /// <summary>面の並び。<see cref="Project"/> の速度は、この順に、軸の正の向きを正とする。</summary>
    public IReadOnlyList<Face> Faces => faces;

    /// <summary>面の速度から、どの格子でも流れ出る量が 0 になるように、圧力の勾配を引く。+y の外の面では p = 0。</summary>
    /// <returns>引いた圧力。</returns>
    public float[] Project(float[] velocity, double tolerance = 1e-6)
    {
        var source = new float[Grid.Cells];
        for (var f = 0; f < faces.Count; f++)
        {
            var (low, high, _, area) = faces[f];
            source[low] -= area * velocity[f];
            if (high >= 0)
                source[high] += area * velocity[f];
        }
        var p = Solve(source, new float[Grid.Cells], tolerance);
        for (var f = 0; f < faces.Count; f++)
            foreach (var (n, w) in gradients[f])
                velocity[f] -= w * p[n];
        return p;
    }

    /// <summary>-∇²p = f を解く。</summary>
    /// <param name="source">格子ごとの f × 体積。</param>
    /// <param name="top">+y の面に接する格子の、面での p の値。ほかの格子の分は使わない。</param>
    /// <param name="tolerance">右辺の大きさに対する、残差の目標。</param>
    public float[] Solve(float[] source, float[] top, double tolerance = 1e-5)
    {
        var right = (float[])source.Clone();
        var i = 0;
        foreach (var c in Grid.Each())
        {
            if (OnTop(Grid, c))
                right[i] += 2f * c.Size * top[i];
            i++;
        }
        given.CopyFromCPU(right);
        x.MemSetToZero();
        var scale = Math.Sqrt(Dot(given, given));
        if (scale == 0)
            return new float[Grid.Cells];
        var (corrections, iterations) = (0, 0);
        var a = levels[0].A;
        for (; corrections < 30; corrections++)
        {
            // rhs = 与えた右辺 - ずらす分。
            Apply(correction, x.View, given.View, rhs.View, -1, 1);
            Apply(a, x.View, rhs.View, r.View, -1, 1);
            var residual = Math.Sqrt(Dot(r, r)) / scale;
            if (residual < tolerance)
                break;
            var goal = Math.Max(residual * 0.1, tolerance * 0.5) * scale;
            Cycle(0, r.View, z.View);
            d.View.CopyFrom(z.View);
            var rz = Dot(r, z);
            for (var k = 0; k < 200; k++)
            {
                Apply(a, d.View, d.View, q.View, 1, 0);
                var step = rz / Dot(d, q);
                combine(Grid.Cells, d.View, x.View, (float)step, 1);
                combine(Grid.Cells, q.View, r.View, (float)-step, 1);
                iterations++;
                if (Math.Sqrt(Dot(r, r)) < goal)
                    break;
                Cycle(0, r.View, z.View);
                var next = Dot(r, z);
                combine(Grid.Cells, z.View, d.View, 1, (float)(next / rz));
                rz = next;
            }
        }
        Spent = (corrections, iterations);
        return x.GetAsArray1D();
    }

    /// <summary>多重格子法の1回の V サイクルで、A out ≈ b を粗く解く。前後の緩和が同じなので、前処理は対称になる。</summary>
    private void Cycle(int l, ArrayView<float> b, ArrayView<float> output)
    {
        var level = levels[l];
        var n = level.Grid.Cells;
        output.SubView(0, n).MemSetToZero(accelerator.DefaultStream);
        var coarsest = l == levels.Count - 1;
        void Smooth(int times)
        {
            for (var k = 0; k < times; k++)
            {
                Apply(level.A, output, b, level.R.View, -1, 1);
                relax(n, output, level.R.View, level.Diagonal.View, 0.8f);
            }
        }
        if (coarsest)
        {
            Smooth(40);
            return;
        }
        Smooth(2);
        var coarse = levels[l + 1];
        Apply(level.A, output, b, level.R.View, -1, 1);
        Apply(level.Restrict!, level.R.View, level.R.View, coarse.B.View, 1, 0);
        Cycle(l + 1, coarse.B.View, coarse.X.View);
        // 値を一定として足し合わせた粗い格子は補正が小さめに出るので、2倍する。
        Apply(level.Prolong!, coarse.X.View, output, output, 2, 1);
        Smooth(2);
    }

    /// <summary>output = sign × (matrix × input) + keep × from。</summary>
    private void Apply(Sparse matrix, ArrayView<float> input, ArrayView<float> from, ArrayView<float> output, float sign, float keep) =>
        apply(matrix.Rows, matrix.Start.View, matrix.Column.View, matrix.Value.View, input, from, output, sign, keep);

    private double Dot(MemoryBuffer1D<float, Stride1D.Dense> a, MemoryBuffer1D<float, Stride1D.Dense> b)
    {
        dot((int)partial.Length, a.View, b.View, partial.View);
        return reduction.Read(partial.View, (int)partial.Length, 1, 1, 1)[0];
    }

    private static void ApplyKernel(Index1D i, ArrayView<int> start, ArrayView<int> column, ArrayView<float> value, ArrayView<float> input, ArrayView<float> from, ArrayView<float> output, float sign, float keep)
    {
        var sum = 0f;
        for (var k = start[i]; k < start[i + 1]; k++)
            sum += value[k] * input[column[k]];
        output[i] = keep == 0 ? sign * sum : sign * sum + keep * from[i];
    }

    private static void RelaxKernel(Index1D i, ArrayView<float> x, ArrayView<float> residual, ArrayView<float> diagonal, float factor) => x[i] += factor * residual[i] / diagonal[i];

    /// <summary>y = a × x + b × y。</summary>
    private static void CombineKernel(Index1D i, ArrayView<float> x, ArrayView<float> y, float a, float b) => y[i] = a * x[i] + b * y[i];

    private static void DotKernel(Index1D block, ArrayView<float> a, ArrayView<float> b, ArrayView<float> partial)
    {
        var sum = 0f;
        var end = IntrinsicMath.Min((block + 1) * Block, a.IntLength);
        for (var i = block * Block; i < end; i++)
            sum += a[i] * b[i];
        partial[block] = sum;
    }

    public void Dispose()
    {
        foreach (var l in levels)
            l.Dispose();
        foreach (var d in new IDisposable[] { correction, x, rhs, given, r, z, d, q, partial, reduction })
            d.Dispose();
    }
}
