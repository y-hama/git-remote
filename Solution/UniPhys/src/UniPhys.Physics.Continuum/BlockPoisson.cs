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

    /// <summary>まとまりごとの、格子の番号の始まりと段。カーネルは、隣の番号を位置から直接求める。表を持たないので、細かさを変える手間は小さい。</summary>
    public struct Layout
    {
        public ArrayView<int> First, Depth;
        /// <summary>格子の6つの面（-x, +x, -y, +y, -z, +z の順）の開き。0 なら流れない。両側の格子で同じ値にする。</summary>
        public ArrayView<float> Open;
        /// <summary>格子が、与えた値へ引かれる強さ。水面や、値を与える外の面。</summary>
        public ArrayView<float> Sink;
        public int X, Y, Z;

        public readonly int Block(int x, int y, int z) => (z * Y + y) * X + x;

        /// <summary>最も細かい格子の位置を含む格子の番号と1辺。領域の外なら -1。</summary>
        public readonly int Find(int x, int y, int z, out int size)
        {
            size = 0;
            if (x < 0 || y < 0 || z < 0 || x >= X * BlockGrid.Side || y >= Y * BlockGrid.Side || z >= Z * BlockGrid.Side)
                return -1;
            var b = Block(x / BlockGrid.Side, y / BlockGrid.Side, z / BlockGrid.Side);
            var l = Depth[b];
            var n = BlockGrid.Side >> l;
            size = 1 << l;
            return First[b] + (((z % BlockGrid.Side) >> l) * n + ((y % BlockGrid.Side) >> l)) * n + ((x % BlockGrid.Side) >> l);
        }
    }

    private sealed class Level : IDisposable
    {
        public required BlockGrid Grid;
        public required Layout Layout;
        public required MemoryBuffer1D<int, Stride1D.Dense> First, Depth;
        public required MemoryBuffer1D<float, Stride1D.Dense> Diagonal, Open, Sink, X, B, R;
        public int Blocks => Grid.X * Grid.Y * Grid.Z;
        public void Dispose()
        {
            foreach (var d in new IDisposable[] { First, Depth, Diagonal, Open, Sink, X, B, R })
                d.Dispose();
        }
    }

    private readonly Accelerator accelerator;
    private readonly bool openTop, even;
    /// <summary>一番粗い段（まとまり1つが格子1つ）の行列。まとまりごとに、6つの面の重みと対角。小さいので、GPU のカーネルを何十回も投げるより、ここで直接解く方が速い。</summary>
    private float[] coarse = [];
    private float[] coarseDiagonal = [];
    private readonly List<Level> levels = [];
    private (List<Face> Faces, List<Dictionary<int, float>> Gradient)? assembled;
    private readonly MemoryBuffer1D<float, Stride1D.Dense> x, rhs, given, r, z, d, q, partial;
    private readonly Reduction<float> reduction;
    private readonly Action<Index1D, Layout, ArrayView<float>, ArrayView<float>, ArrayView<float>, float, float, int> apply;
    private readonly Action<Index1D, Layout, ArrayView<float>> diagonal;
    private readonly Action<Index1D, Layout, Layout> coarsen;
    private readonly Action<Index1D, Layout, Layout, ArrayView<float>, ArrayView<float>> restrict;
    private readonly Action<Index1D, Layout, Layout, ArrayView<float>, ArrayView<float>> prolong;
    private readonly Action<Index1D, ArrayView<float>, ArrayView<float>, ArrayView<float>, float, int> relax;
    private readonly Action<Index1D, ArrayView<float>, ArrayView<float>, float, float, int> combine;
    private readonly Action<Index1D, ArrayView<float>, ArrayView<float>, ArrayView<float>> dot;

    public BlockGrid Grid { get; }
    /// <summary>前の解を初めの値にする。続けて解く問題が少しずつ変わる時に、反復が減る。</summary>
    public bool Warm { get; set; }
    /// <summary>直近の <see cref="Solve"/> で、遅延補正を繰り返した回数と、共役勾配法の反復の合計。</summary>
    public (int Corrections, int Iterations) Spent { get; private set; }
    /// <summary>直近の <see cref="Solve"/> が終わった時の、右辺の大きさに対する残差。</summary>
    public double Residual { get; private set; }

    /// <param name="openTop">+y の外の面が、値を与える面。false なら壁（外の面がすべて流束 0 の時、解は定数だけ不定になる）。</param>
    public BlockPoisson(Accelerator accelerator, BlockGrid grid, bool openTop = true)
    {
        (this.accelerator, Grid, this.openTop) = (accelerator, grid, openTop);
        even = grid.Each().Select(c => c.Size).Distinct().Count() == 1;
        apply = accelerator.LoadAutoGroupedStreamKernel<Index1D, Layout, ArrayView<float>, ArrayView<float>, ArrayView<float>, float, float, int>(ApplyKernel);
        diagonal = accelerator.LoadAutoGroupedStreamKernel<Index1D, Layout, ArrayView<float>>(DiagonalKernel);
        coarsen = accelerator.LoadAutoGroupedStreamKernel<Index1D, Layout, Layout>(CoarsenKernel);
        restrict = accelerator.LoadAutoGroupedStreamKernel<Index1D, Layout, Layout, ArrayView<float>, ArrayView<float>>(RestrictKernel);
        prolong = accelerator.LoadAutoGroupedStreamKernel<Index1D, Layout, Layout, ArrayView<float>, ArrayView<float>>(ProlongKernel);
        relax = accelerator.LoadAutoGroupedStreamKernel<Index1D, ArrayView<float>, ArrayView<float>, ArrayView<float>, float, int>(RelaxKernel);
        combine = accelerator.LoadAutoGroupedStreamKernel<Index1D, ArrayView<float>, ArrayView<float>, float, float, int>(CombineKernel);
        dot = accelerator.LoadAutoGroupedStreamKernel<Index1D, ArrayView<float>, ArrayView<float>, ArrayView<float>>(DotKernel);

        // 段を 0 から順に切り上げた格子を重ねる。
        for (var least = 0; least < BlockGrid.Levels; least++)
        {
            var g = least == 0 ? grid : grid.Coarser(least);
            var count = g.X * g.Y * g.Z;
            var (first, depth) = (new int[count], new int[count]);
            for (var (b, at) = (0, 0); b < count; b++)
            {
                (first[b], depth[b]) = (at, g.Level(b % g.X, b / g.X % g.Y, b / (g.X * g.Y)));
                var n = BlockGrid.Side >> depth[b];
                at += n * n * n;
            }
            var (firsts, depths) = (accelerator.Allocate1D(first), accelerator.Allocate1D(depth));
            var (open, sink) = (accelerator.Allocate1D<float>(6L * g.Cells), accelerator.Allocate1D<float>(g.Cells));
            var level = new Level
            {
                Grid = g, First = firsts, Depth = depths, Open = open, Sink = sink, Layout = new() { First = firsts.View, Depth = depths.View, Open = open.View, Sink = sink.View, X = g.X, Y = g.Y, Z = g.Z },
                Diagonal = accelerator.Allocate1D<float>(g.Cells), X = accelerator.Allocate1D<float>(g.Cells), B = accelerator.Allocate1D<float>(g.Cells), R = accelerator.Allocate1D<float>(g.Cells),
            };
            levels.Add(level);
        }
        MemoryBuffer1D<float, Stride1D.Dense> New() => accelerator.Allocate1D<float>(grid.Cells);
        (x, rhs, given, r, z, d, q, partial) = (New(), New(), New(), New(), New(), New(), New(), accelerator.Allocate1D<float>((grid.Cells + Block - 1) / Block));
        reduction = new(accelerator);
        // 確保した直後の中身は決まっていない。前の解から始める（Warm）時の初めの値は 0。
        x.MemSetToZero();

        // 初めは、中の面はすべて開き、+y の外の面は値を与える面。
        float[] faces = [.. Enumerable.Repeat(1f, 6 * grid.Cells)];
        float[] sinks = [.. grid.Each().Select(c => openTop && OnTop(grid, c) ? 2f * c.Size : 0)];
        // 壁だけの時は、解の定数の分が決まらず、丸めの誤差で大きくなり続けるので、1つの格子を 0 へ引いて決める（右辺の和は 0 なので、解は変わらない）。
        if (!openTop)
            sinks[0] = 1;
        SetSurface(faces, sinks);
    }

    /// <summary>
    /// 面の開き（塞がれていない割合 ÷ 密度の比）と、値へ引かれる強さを与える。水面は、水の格子と空気の格子の間の面を閉じ、
    /// 水の格子に 面積 ÷ 水面までの距離 の強さを与える（ゴーストフルイド法）。空気の格子は、面をすべて閉じて強さを 1 にする。
    /// </summary>
    public void SetSurface(float[] open, float[] sink)
    {
        levels[0].Open.CopyFromCPU(open);
        levels[0].Sink.CopyFromCPU(sink);
        for (var l = 1; l < levels.Count; l++)
            coarsen(levels[l].Blocks, levels[l - 1].Layout, levels[l].Layout);
        foreach (var level in levels)
            diagonal(level.Blocks, level.Layout, level.Diagonal.View);
        var last = levels[^1];
        coarse = last.Open.GetAsArray1D();
        coarseDiagonal = last.Diagonal.GetAsArray1D();
        for (var f = 0; f < coarse.Length; f++)
            coarse[f] *= BlockGrid.Side;
    }

    /// <summary>一番粗い段を、対角を前処理にした共役勾配法で解く。</summary>
    private float[] SolveCoarse(float[] b)
    {
        var g = levels[^1].Grid;
        var n = b.Length;
        var (x, r, z, d, q) = (new float[n], (float[])b.Clone(), new float[n], new float[n], new float[n]);
        var rz = 0.0;
        var start = 0.0;
        for (var i = 0; i < n; i++)
        {
            d[i] = z[i] = coarseDiagonal[i] > 0 ? r[i] / coarseDiagonal[i] : 0;
            rz += r[i] * z[i];
            start += r[i] * r[i];
        }
        for (var k = 0; k < 4 * n && rz > 0; k++)
        {
            var dq = 0.0;
            for (var i = 0; i < n; i++)
            {
                var (cx, cy, cz) = (i % g.X, i / g.X % g.Y, i / (g.X * g.Y));
                var v = coarseDiagonal[i] * d[i];
                if (cx > 0) v -= coarse[6 * i] * d[i - 1];
                if (cx < g.X - 1) v -= coarse[6 * i + 1] * d[i + 1];
                if (cy > 0) v -= coarse[6 * i + 2] * d[i - g.X];
                if (cy < g.Y - 1) v -= coarse[6 * i + 3] * d[i + g.X];
                if (cz > 0) v -= coarse[6 * i + 4] * d[i - g.X * g.Y];
                if (cz < g.Z - 1) v -= coarse[6 * i + 5] * d[i + g.X * g.Y];
                q[i] = v;
                dq += d[i] * v;
            }
            if (dq <= 0)
                break;
            var step = (float)(rz / dq);
            var (left, next) = (0.0, 0.0);
            for (var i = 0; i < n; i++)
            {
                x[i] += step * d[i];
                r[i] -= step * q[i];
                z[i] = coarseDiagonal[i] > 0 ? r[i] / coarseDiagonal[i] : 0;
                left += r[i] * r[i];
                next += r[i] * z[i];
            }
            if (left < 1e-8 * start)
                break;
            var keep = (float)(next / rz);
            for (var i = 0; i < n; i++)
                d[i] = z[i] + keep * d[i];
            rz = next;
        }
        return x;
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

    private static bool OnTop(BlockGrid g, (int X, int Y, int Z, int Size) c) => c.Y + c.Size == g.Y * BlockGrid.Side;

    private static double Middle((int X, int Y, int Z, int Size) c, int axis) => (axis == 0 ? c.X : axis == 1 ? c.Y : c.Z) + c.Size / 2.0;

    /// <summary>格子の間の面と、+y の外の面。Low は軸の負の側、High は正の側の格子の番号（外の面は -1）。</summary>
    public readonly record struct Face(int Low, int High, int Axis, int Area);

    /// <summary>
    /// 面ごとの、p の勾配の重み。大きさの違う格子の間では、粗い側の値を、その勾配で細かい格子の正面へずらしてから差を取る。
    /// <see cref="Project"/> で使う。解く時は、同じ式をカーネルで直接計算する。
    /// </summary>
    private static (List<Face> Faces, List<Dictionary<int, float>> Gradient) Assemble(BlockGrid g, bool openTop)
    {
        var cells = g.Each().ToArray();
        var (faces, gradients) = (new List<Face>(), new List<Dictionary<int, float>>());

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
                        }
                    }
                faces.Add(new(low, high, axis, area));
                gradients.Add(row);
            }
            if (openTop && OnTop(g, cells[i]))
            {
                faces.Add(new(i, -1, 1, cells[i].Size * cells[i].Size));
                gradients.Add(new() { [i] = -2f / cells[i].Size });
            }
        }
        return (faces, gradients);
    }

    /// <summary>面の並び。<see cref="Project"/> の速度は、この順に、軸の正の向きを正とする。</summary>
    public IReadOnlyList<Face> Faces => (assembled ??= Assemble(Grid, openTop)).Faces;

    /// <remarks>面の開きは与えられていない（すべて開き、+y の外の面が p = 0）とする。</remarks>
    /// <summary>面の速度から、どの格子でも流れ出る量が 0 になるように、圧力の勾配を引く。+y の外の面では p = 0。</summary>
    /// <returns>引いた圧力。</returns>
    /// <param name="surface">+y の外の面で与える p の値（面の順。ほかの面の分は使わない）。省けば 0。</param>
    public float[] Project(float[] velocity, double tolerance = 1e-6, float[]? surface = null)
    {
        var (faces, gradients) = assembled ??= Assemble(Grid, openTop);
        var source = new float[Grid.Cells];
        for (var f = 0; f < faces.Count; f++)
        {
            var (low, high, _, area) = faces[f];
            source[low] -= area * velocity[f];
            if (high >= 0)
                source[high] += area * velocity[f];
        }
        var value = new float[Grid.Cells];
        for (var f = 0; surface is not null && f < faces.Count; f++)
            if (faces[f].High < 0)
                value[faces[f].Low] = surface[f];
        var p = Solve(source, value, tolerance);
        for (var f = 0; f < faces.Count; f++)
            foreach (var (n, w) in gradients[f])
                velocity[f] -= w * p[n];
        for (var f = 0; surface is not null && f < faces.Count; f++)
            if (faces[f].High < 0)
                velocity[f] -= surface[f] * (float)Math.Sqrt(1.0 / faces[f].Area) * 2f;
        return p;
    }

    /// <summary>-∇²p = f を解く。</summary>
    /// <param name="source">格子ごとの f × 体積。</param>
    /// <param name="value">格子が引かれる p の値（水面や +y の外の面での値）。引かれない格子の分は使わない。</param>
    /// <param name="tolerance">右辺の大きさに対する、残差の目標。</param>
    public float[] Solve(float[] source, float[] value, double tolerance = 1e-5)
    {
        var right = (float[])source.Clone();
        var sink = levels[0].Sink.GetAsArray1D();
        for (var i = 0; i < right.Length; i++)
            right[i] += sink[i] * value[i];
        given.CopyFromCPU(right);
        if (!Warm)
            x.MemSetToZero();
        var scale = Math.Sqrt(Dot(given, given));
        if (scale == 0)
            return new float[Grid.Cells];
        var (corrections, iterations) = (0, 0);
        var a = levels[0];
        for (; corrections < 30; corrections++)
        {
            // rhs = 与えた右辺 - ずらす分。
            Apply(a, x.View, given.View, rhs.View, -1, 1, correction: true);
            Apply(a, x.View, rhs.View, r.View, -1, 1);
            var residual = Math.Sqrt(Dot(r, r)) / scale;
            // 右辺が 0 に近いと、単精度では目標まで下がらないことがある。下がらなくなったら止める（残差は Residual に残る）。
            var stalled = corrections > 0 && residual > 0.9 * Residual;
            // 数でなくなると、どの判定も成り立たず、上限まで回り続ける。
            if (!double.IsFinite(residual))
                throw new InvalidOperationException("圧力の解が数でなくなりました。入力か、前の解に、有限でない値があります。");
            Residual = residual;
            if (residual < tolerance || stalled)
                break;
            // 細かさが同じなら、ずらす分が無いので、1回で目標まで解く（途中でやり直すと、反復が増える）。
            var goal = Math.Max(even ? 0 : residual * 0.1, tolerance * 0.5) * scale;
            Cycle(0, r.View, z.View);
            d.View.CopyFrom(z.View);
            var rz = Dot(r, z);
            for (var k = 0; k < 200; k++)
            {
                Apply(a, d.View, d.View, q.View, 1, 0);
                var step = rz / Dot(d, q);
                combine(Chunks(Grid.Cells), d.View, x.View, (float)step, 1, Grid.Cells);
                combine(Chunks(Grid.Cells), q.View, r.View, (float)-step, 1, Grid.Cells);
                iterations++;
                if (Math.Sqrt(Dot(r, r)) < goal)
                    break;
                Cycle(0, r.View, z.View);
                var next = Dot(r, z);
                combine(Chunks(Grid.Cells), z.View, d.View, 1, (float)(next / rz), Grid.Cells);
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
                Apply(level, output, b, level.R.View, -1, 1);
                relax(Chunks(n), output, level.R.View, level.Diagonal.View, 0.8f, n);
            }
        }
        if (coarsest)
        {
            var given = new float[n];
            b.SubView(0, n).CopyToCPU(accelerator.DefaultStream, given);
            accelerator.Synchronize();
            var solved = SolveCoarse(given);
            output.SubView(0, n).CopyFromCPU(accelerator.DefaultStream, solved);
            accelerator.Synchronize();
            return;
        }
        Smooth(2);
        var coarse = levels[l + 1];
        Apply(level, output, b, level.R.View, -1, 1);
        restrict(coarse.Blocks, level.Layout, coarse.Layout, level.R.View, coarse.B.View);
        Cycle(l + 1, coarse.B.View, coarse.X.View);
        // 値を一定として足し合わせた粗い格子は補正が小さめに出るので、2倍する。
        prolong(level.Blocks, level.Layout, coarse.Layout, coarse.X.View, output);
        Smooth(2);
    }

    /// <summary>output = sign × (行列 × input) + keep × from。correction なら、行列は大きさの違う格子の間のずらす分。</summary>
    private void Apply(Level level, ArrayView<float> input, ArrayView<float> from, ArrayView<float> output, float sign, float keep, bool correction = false) =>
        apply(level.Blocks, level.Layout, input, from, output, sign, keep, correction ? 1 : 0);

    private static int Chunks(int length) => (length + Block - 1) / Block;

    private double Dot(MemoryBuffer1D<float, Stride1D.Dense> a, MemoryBuffer1D<float, Stride1D.Dense> b)
    {
        dot((int)partial.Length, a.View, b.View, partial.View);
        return reduction.Read(partial.View, (int)partial.Length, 1, 1, 1)[0];
    }

    private static void ApplyKernel(Index1D block, Layout g, ArrayView<float> p, ArrayView<float> from, ArrayView<float> output, float sign, float keep, int correction)
    {
        var l = g.Depth[block];
        var (n, size) = (BlockGrid.Side >> l, 1 << l);
        int bx = block % g.X * BlockGrid.Side, by = block / g.X % g.Y * BlockGrid.Side, bz = block / (g.X * g.Y) * BlockGrid.Side;
        var (first, m) = (g.First[block], n * n * n);
        // 6方向の隣のまとまりの、格子の番号の始まり。無ければ -1、段が違えば -2（位置から探す）。
        var (xl, xh) = (Across(g, block, -1, 0, 0, l), Across(g, block, 1, 0, 0, l));
        var (yl, yh) = (Across(g, block, 0, -1, 0, l), Across(g, block, 0, 1, 0, l));
        var (zl, zh) = (Across(g, block, 0, 0, -1, l), Across(g, block, 0, 0, 1, l));
        var uneven = xl == -2 || xh == -2 || yl == -2 || yh == -2 || zl == -2 || zh == -2;
                for (var (k, cz) = (0, 0); cz < n; cz++)
        for (var cy = 0; cy < n; cy++)
        for (var cx = 0; cx < n; cx++, k++)
        {
            var i = first + k;
            float sum;
            var edge = cx == 0 || cy == 0 || cz == 0 || cx == n - 1 || cy == n - 1 || cz == n - 1;
            if (!edge)
                // まとまりの中は一様な格子。
                sum = correction != 0 ? 0 : size * (g.Open[6 * i] * (p[i] - p[i - 1]) + g.Open[6 * i + 1] * (p[i] - p[i + 1]) + g.Open[6 * i + 2] * (p[i] - p[i - n]) + g.Open[6 * i + 3] * (p[i] - p[i + n])
                    + g.Open[6 * i + 4] * (p[i] - p[i - n * n]) + g.Open[6 * i + 5] * (p[i] - p[i + n * n])) + g.Sink[i] * p[i];
            else if (!uneven)
            {
                // 同じ段の隣だけなら、番号は位置の計算で決まる。
                sum = 0;
                if (correction == 0)
                {
                    var here = p[i];
                    var o = 6 * i;
                    if (cx > 0) sum += g.Open[o] * (here - p[i - 1]); else if (xl >= 0) sum += g.Open[o] * (here - p[xl + k + n - 1]);
                    if (cx < n - 1) sum += g.Open[o + 1] * (here - p[i + 1]); else if (xh >= 0) sum += g.Open[o + 1] * (here - p[xh + k - (n - 1)]);
                    if (cy > 0) sum += g.Open[o + 2] * (here - p[i - n]); else if (yl >= 0) sum += g.Open[o + 2] * (here - p[yl + k + (n - 1) * n]);
                    if (cy < n - 1) sum += g.Open[o + 3] * (here - p[i + n]); else if (yh >= 0) sum += g.Open[o + 3] * (here - p[yh + k - (n - 1) * n]);
                    if (cz > 0) sum += g.Open[o + 4] * (here - p[i - n * n]); else if (zl >= 0) sum += g.Open[o + 4] * (here - p[zl + k + (n - 1) * n * n]);
                    if (cz < n - 1) sum += g.Open[o + 5] * (here - p[i + n * n]); else if (zh >= 0) sum += g.Open[o + 5] * (here - p[zh + k - (n - 1) * n * n]);
                    sum = size * sum + g.Sink[i] * here;
                }
            }
            else
                sum = Edge(g, p, i, bx + cx * size, by + cy * size, bz + cz * size, size, correction);
            output[i] = keep == 0 ? sign * sum : sign * sum + keep * from[i];
        }
    }

    private static int Across(Layout g, int block, int dx, int dy, int dz, int level)
    {
        int x = block % g.X + dx, y = block / g.X % g.Y + dy, z = block / (g.X * g.Y) + dz;
        if (x < 0 || y < 0 || z < 0 || x >= g.X || y >= g.Y || z >= g.Z)
            return -1;
        var b = g.Block(x, y, z);
        return g.Depth[b] == level ? g.First[b] : -2;
    }

    /// <summary>まとまりの端の格子の、行列との積の1行。</summary>
    private static float Edge(Layout g, ArrayView<float> p, int i, int x, int y, int z, int size, int correction)
    {
        var sum = 0f;
        for (var side = 0; side < 6; side++)
        {
            var (axis, way) = (side / 2, side % 2 * 2 - 1);
            var step = way > 0 ? size : -1;
            var found = g.Find(x + (axis == 0 ? step : 0), y + (axis == 1 ? step : 0), z + (axis == 2 ? step : 0), out var other);
            if (found < 0)
                continue;
            if (other == size)
            {
                if (correction == 0)
                    sum += g.Open[6 * i + side] * size * (p[i] - p[found]);
            }
            else if (other > size)
            {
                // 粗い隣。流れは w (p_j + ∇p_j・ずれ - p_i)。
                var w = g.Open[6 * i + side] * 2f * size * size / (size + other);
                if (correction == 0)
                    sum += w * (p[i] - p[found]);
                else
                    for (var t = 0; t < 3; t++)
                        if (t != axis)
                        {
                            var at = t == 0 ? x : t == 1 ? y : z;
                            var offset = at + size * 0.5f - (at / other * other + other * 0.5f);
                            sum -= w * offset * Slope(g, p, found, x + (axis == 0 ? step : 0), y + (axis == 1 ? step : 0), z + (axis == 2 ? step : 0), other, t);
                        }
            }
            else
            {
                // 細かい隣は4つ。
                var half = size / 2;
                var (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
                for (var k = 0; k < 4; k++)
                {
                    int du = (k & 1) * half, dv = (k >> 1) * half;
                    var n = g.Find(x + (axis == 0 ? step : u == 0 ? du : v == 0 ? dv : 0), y + (axis == 1 ? step : u == 1 ? du : v == 1 ? dv : 0), z + (axis == 2 ? step : u == 2 ? du : v == 2 ? dv : 0), out _);
                    // 開きは、細かい側の向かい合う面の値。
                    var w = g.Open[6 * n + (side ^ 1)] * 2f * half * half / (size + half);
                    if (correction == 0)
                        sum += w * (p[i] - p[n]);
                    else
                    {
                        sum += w * (du + half * 0.5f - size * 0.5f) * Slope(g, p, i, x, y, z, size, u);
                        sum += w * (dv + half * 0.5f - size * 0.5f) * Slope(g, p, i, x, y, z, size, v);
                    }
                }
            }
        }
        if (correction == 0)
            sum += g.Sink[i] * p[i];
        return sum;
    }

    /// <summary>位置 (x, y, z) を含む1辺 size の格子 i の、軸 axis の向きの勾配。両側の隣（細かければ平均）の値と位置の差で求め、隣が無い側は自分を使う。</summary>
    internal static float Slope(Layout g, ArrayView<float> p, int i, int x, int y, int z, int size, int axis)
    {
        x = x / size * size;
        y = y / size * size;
        z = z / size * size;
        var own = (axis == 0 ? x : axis == 1 ? y : z) + size * 0.5f;
        float low = p[i], high = p[i], from = own, to = own;
        for (var way = 0; way < 2; way++)
        {
            var step = way > 0 ? size : -1;
            var (nx, ny, nz) = (x + (axis == 0 ? step : 0), y + (axis == 1 ? step : 0), z + (axis == 2 ? step : 0));
            var found = g.Find(nx, ny, nz, out var other);
            if (found < 0 || other >= size && g.Open[6 * i + 2 * axis + way] == 0)
                continue;
            float value, at;
            if (other >= size)
            {
                value = p[found];
                var start = axis == 0 ? nx : axis == 1 ? ny : nz;
                at = (start < 0 ? 0 : start / other * other) + other * 0.5f;
            }
            else
            {
                var half = size / 2;
                var (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
                value = 0;
                for (var k = 0; k < 4; k++)
                {
                    int du = (k & 1) * half, dv = (k >> 1) * half;
                    value += 0.25f * p[g.Find(nx + (u == 0 ? du : v == 0 ? dv : 0), ny + (u == 1 ? du : v == 1 ? dv : 0), nz + (u == 2 ? du : v == 2 ? dv : 0), out _)];
                }
                at = (way > 0 ? own + size * 0.5f + half * 0.5f : own - size * 0.5f - half * 0.5f);
            }
            if (way > 0)
                (high, to) = (value, at);
            else
                (low, from) = (value, at);
        }
        return to > from ? (high - low) / (to - from) : 0;
    }

    /// <summary>粗い格子の面の開きは、その面に並ぶ細かい格子の平均。値へ引かれる強さは足し合わせ、距離が倍になる分だけ弱める。</summary>
    private static void CoarsenKernel(Index1D block, Layout fine, Layout coarse)
    {
        int l = fine.Depth[block], m = coarse.Depth[block];
        int n = BlockGrid.Side >> l, c = BlockGrid.Side >> m, ratio = 1 << (m - l);
        for (var k = 0; k < c * c * c; k++)
        {
            var to = coarse.First[block] + k;
            var sink = 0f;
            float a = 0, b = 0, d = 0, e = 0, f = 0, h = 0;
            for (var j = 0; j < ratio * ratio * ratio; j++)
            {
                int u = j % ratio, v = j / ratio % ratio, w = j / (ratio * ratio);
                var from = fine.First[block] + ((k / (c * c) * ratio + w) * n + k / c % c * ratio + v) * n + k % c * ratio + u;
                sink += fine.Sink[from];
                if (u == 0) a += fine.Open[6 * from];
                if (u == ratio - 1) b += fine.Open[6 * from + 1];
                if (v == 0) d += fine.Open[6 * from + 2];
                if (v == ratio - 1) e += fine.Open[6 * from + 3];
                if (w == 0) f += fine.Open[6 * from + 4];
                if (w == ratio - 1) h += fine.Open[6 * from + 5];
            }
            var share = 1f / (ratio * ratio);
            coarse.Open[6 * to] = a * share;
            coarse.Open[6 * to + 1] = b * share;
            coarse.Open[6 * to + 2] = d * share;
            coarse.Open[6 * to + 3] = e * share;
            coarse.Open[6 * to + 4] = f * share;
            coarse.Open[6 * to + 5] = h * share;
            coarse.Sink[to] = ratio == 1 ? sink : sink / ratio;
        }
    }

    private static void DiagonalKernel(Index1D block, Layout g, ArrayView<float> diagonal)
    {
        var l = g.Depth[block];
        var (n, size) = (BlockGrid.Side >> l, 1 << l);
        var i = g.First[block];
        for (var k = 0; k < n * n * n; k++, i++)
        {
            int x = block % g.X * BlockGrid.Side + k % n * size, y = block / g.X % g.Y * BlockGrid.Side + k / n % n * size, z = block / (g.X * g.Y) * BlockGrid.Side + k / (n * n) * size;
            var sum = g.Sink[i];
            for (var side = 0; side < 6; side++)
            {
                var (axis, step) = (side / 2, side % 2 > 0 ? size : -1);
                var found = g.Find(x + (axis == 0 ? step : 0), y + (axis == 1 ? step : 0), z + (axis == 2 ? step : 0), out var other);
                if (found < 0)
                    continue;
                if (other >= size)
                    sum += g.Open[6 * i + side] * 2f * size * size / (size + other);
                else
                {
                    var (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
                    for (var j = 0; j < 4; j++)
                    {
                        int du = (j & 1) * other, dv = (j >> 1) * other;
                        var n4 = g.Find(x + (axis == 0 ? step : u == 0 ? du : v == 0 ? dv : 0), y + (axis == 1 ? step : u == 1 ? du : v == 1 ? dv : 0), z + (axis == 2 ? step : u == 2 ? du : v == 2 ? dv : 0), out _);
                        sum += g.Open[6 * n4 + (side ^ 1)] * 2f * other * other / (size + other);
                    }
                }
            }
            diagonal[i] = sum;
        }
    }

    /// <summary>細かい方の残りを、同じ場所の粗い格子へ足し合わせる。まとまりの中だけで決まる。</summary>
    private static void RestrictKernel(Index1D block, Layout fine, Layout coarse, ArrayView<float> from, ArrayView<float> to)
    {
        int l = fine.Depth[block], m = coarse.Depth[block];
        int n = BlockGrid.Side >> l, c = BlockGrid.Side >> m, ratio = 1 << (m - l);
        for (var k = 0; k < c * c * c; k++)
        {
            var sum = 0f;
            for (var j = 0; j < ratio * ratio * ratio; j++)
            {
                int x = k % c * ratio + j % ratio, y = k / c % c * ratio + j / ratio % ratio, z = k / (c * c) * ratio + j / (ratio * ratio);
                sum += from[fine.First[block] + (z * n + y) * n + x];
            }
            to[coarse.First[block] + k] = sum;
        }
    }

    /// <summary>粗い方の解を足す。値を一定として足し合わせた粗い格子は補正が小さめに出るので、2倍する。</summary>
    private static void ProlongKernel(Index1D block, Layout fine, Layout coarse, ArrayView<float> from, ArrayView<float> to)
    {
        int l = fine.Depth[block], m = coarse.Depth[block];
        int n = BlockGrid.Side >> l, c = BlockGrid.Side >> m, shift = m - l;
        for (var k = 0; k < n * n * n; k++)
        {
            int x = (k % n) >> shift, y = (k / n % n) >> shift, z = (k / (n * n)) >> shift;
            to[fine.First[block] + k] += 2 * from[coarse.First[block] + (z * c + y) * c + x];
        }
    }

    private static void RelaxKernel(Index1D block, ArrayView<float> x, ArrayView<float> residual, ArrayView<float> diagonal, float factor, int length)
    {
        var end = IntrinsicMath.Min((block + 1) * Block, length);
        for (var i = block * Block; i < end; i++)
            x[i] += factor * residual[i] / diagonal[i];
    }

    /// <summary>y = a × x + b × y。</summary>
    private static void CombineKernel(Index1D block, ArrayView<float> x, ArrayView<float> y, float a, float b, int length)
    {
        var end = IntrinsicMath.Min((block + 1) * Block, length);
        for (var i = block * Block; i < end; i++)
            y[i] = a * x[i] + b * y[i];
    }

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
        foreach (var d in new IDisposable[] { x, rhs, given, r, z, d, q, partial, reduction })
            d.Dispose();
    }
}
