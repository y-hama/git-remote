using ILGPU;
using ILGPU.Runtime;

namespace UniPhys.Physics.Continuum;

/// <summary>
/// <see cref="BlockGrid"/> の上の量を、決まった回転する流れで運ぶ（保存形、面の値は風上の格子の一次の再構成、時間は2段のルンゲ・クッタ法）。
/// 流れは y の軸のまわりの剛体回転。速度は1次式なので、面の中心の値がそのまま面の平均で、どの大きさの格子でも発散が 0。
/// </summary>
/// <remarks>
/// 細かさはまとまりごとに、量の形を一次式で表せる度合いで決める。格子を変える時は、粗くする側は平均、細かくする側は一次の再構成で移し、総量を保つ。
/// </remarks>
public sealed class BlockAdvection : IDisposable
{
    /// <summary>回転の中心（最も細かい格子の位置）と角速度。</summary>
    public struct Spin
    {
        public float X, Z, Rate;
    }

    private readonly Accelerator accelerator;
    private readonly Action<Index1D, BlockPoisson.Layout, Spin, ArrayView<float>, ArrayView<float>, ArrayView<float>, float, float> stage;
    private MemoryBuffer1D<int, Stride1D.Dense> first = null!, depth = null!;
    private MemoryBuffer1D<float, Stride1D.Dense> open = null!, sink = null!, q = null!, half = null!, next = null!;
    private BlockPoisson.Layout layout;
    private readonly Spin spin;

    public BlockGrid Grid { get; private set; }

    public BlockAdvection(Accelerator accelerator, BlockGrid grid, Spin spin, Func<double, double, double, double> initial)
    {
        (this.accelerator, this.spin) = (accelerator, spin);
        stage = accelerator.LoadAutoGroupedStreamKernel<Index1D, BlockPoisson.Layout, Spin, ArrayView<float>, ArrayView<float>, ArrayView<float>, float, float>(StageKernel);
        Grid = grid;
        Allocate(grid, [.. grid.Each().Select(c => (float)initial(c.X + c.Size / 2.0, c.Y + c.Size / 2.0, c.Z + c.Size / 2.0))]);
    }

    private void Allocate(BlockGrid grid, float[] values)
    {
        foreach (var d in new IDisposable?[] { first, depth, open, sink, q, half, next })
            d?.Dispose();
        Grid = grid;
        var count = grid.X * grid.Y * grid.Z;
        var (starts, levels) = (new int[count], new int[count]);
        for (var (b, at) = (0, 0); b < count; b++)
        {
            (starts[b], levels[b]) = (at, grid.Level(b % grid.X, b / grid.X % grid.Y, b / (grid.X * grid.Y)));
            var n = BlockGrid.Side >> levels[b];
            at += n * n * n;
        }
        (first, depth) = (accelerator.Allocate1D(starts), accelerator.Allocate1D(levels));
        // 勾配はすべての面が開いているとして求める。
        open = accelerator.Allocate1D<float>(6L * grid.Cells);
        open.CopyFromCPU([.. Enumerable.Repeat(1f, 6 * grid.Cells)]);
        sink = accelerator.Allocate1D<float>(grid.Cells);
        (q, half, next) = (accelerator.Allocate1D(values), accelerator.Allocate1D<float>(grid.Cells), accelerator.Allocate1D<float>(grid.Cells));
        layout = new() { First = first.View, Depth = depth.View, Open = open.View, Sink = sink.View, X = grid.X, Y = grid.Y, Z = grid.Z };
    }

    public float[] Values() => q.GetAsArray1D();

    /// <summary>時間 dt だけ運ぶ。dt は最も細かい格子の幅と時間の単位で表す。</summary>
    public void Step(float dt)
    {
        var blocks = Grid.X * Grid.Y * Grid.Z;
        // half = q + dt L(q)、next = (q + half + dt L(half)) / 2
        stage(blocks, layout, spin, q.View, q.View, half.View, dt, 0);
        stage(blocks, layout, spin, half.View, q.View, next.View, dt, 1);
        (q, next) = (next, q);
        accelerator.Synchronize();
    }

    /// <summary>量の形に合わせて、まとまりの段を選び直す。</summary>
    /// <param name="tolerance">一次式からのずれの上限（量の最大に対する割合）。</param>
    public void Adapt(float tolerance)
    {
        var fine = Fine();
        var (nx, ny, nz) = (Grid.X * BlockGrid.Side, Grid.Y * BlockGrid.Side, Grid.Z * BlockGrid.Side);
        var scale = fine.Max(Math.Abs);
        var wanted = Choose(Grid.X, Grid.Y, Grid.Z, fine, tolerance * scale);
        var grid = new BlockGrid(Grid.X, Grid.Y, Grid.Z, (x, y, z) => wanted[(z * Grid.Y + y) * Grid.X + x]);
        var same = true;
        for (var z = 0; z < Grid.Z; z++)
            for (var y = 0; y < Grid.Y; y++)
                for (var x = 0; x < Grid.X; x++)
                    same &= grid.Level(x, y, z) == Grid.Level(x, y, z);
        if (same)
            return;
        var values = new float[grid.Cells];
        var i = 0;
        foreach (var (cx, cy, cz, size) in grid.Each())
        {
            var sum = 0.0;
            for (var z = cz; z < cz + size; z++)
                for (var y = cy; y < cy + size; y++)
                    for (var x = cx; x < cx + size; x++)
                        sum += fine[(z * ny + y) * nx + x];
            values[i++] = (float)(sum / (size * size * size));
        }
        Allocate(grid, values);
    }

    /// <summary>まとまりごとに、周り4格子まで含めて、粗い格子の一次式で許す誤差に収まる一番粗い段を選ぶ。</summary>
    public static int[] Choose(int bx, int by, int bz, float[] fine, float allowed)
    {
        const int side = BlockGrid.Side, around = 4;
        var (nx, ny, nz) = (bx * side, by * side, bz * side);
        var found = new int[bx * by * bz];
        for (var b = 0; b < found.Length; b++)
        {
            int ox = b % bx * side, oy = b / bx % by * side, oz = b / (bx * by) * side;
            var level = 0;
            for (var l = 1; l < BlockGrid.Levels; l++)
            {
                var size = 1 << l;
                var worst = 0.0;
                for (var cz = oz - around; cz < oz + side + around && worst <= allowed; cz += size)
                    for (var cy = oy; cy < oy + side && worst <= allowed; cy += size)
                        for (var cx = ox - around; cx < ox + side + around && worst <= allowed; cx += size)
                        {
                            double mean = 0, gx = 0, gy = 0, gz = 0, norm = 0;
                            float At(int x, int y, int z) => fine[(Math.Clamp(z, 0, nz - 1) * ny + Math.Clamp(y, 0, ny - 1)) * nx + Math.Clamp(x, 0, nx - 1)];
                            for (var k = 0; k < size * size * size; k++)
                            {
                                int u = k % size, v = k / size % size, w = k / (size * size);
                                double du = u - (size - 1) / 2.0, dv = v - (size - 1) / 2.0, dw = w - (size - 1) / 2.0, value = At(cx + u, cy + v, cz + w);
                                mean += value;
                                gx += value * du;
                                gy += value * dv;
                                gz += value * dw;
                                norm += du * du;
                            }
                            mean /= size * size * size;
                            (gx, gy, gz) = (gx / norm, gy / norm, gz / norm);
                            for (var k = 0; k < size * size * size; k++)
                            {
                                int u = k % size, v = k / size % size, w = k / (size * size);
                                double du = u - (size - 1) / 2.0, dv = v - (size - 1) / 2.0, dw = w - (size - 1) / 2.0;
                                worst = Math.Max(worst, Math.Abs(At(cx + u, cy + v, cz + w) - mean - gx * du - gy * dv - gz * dw));
                            }
                        }
                if (worst > allowed)
                    break;
                level = l;
            }
            found[b] = level;
        }
        return found;
    }

    /// <summary>最も細かい格子の並びの値（粗い格子は一次の再構成。平均は変わらない）。</summary>
    public float[] Fine()
    {
        var values = Values();
        var (nx, ny, nz) = (Grid.X * BlockGrid.Side, Grid.Y * BlockGrid.Side, Grid.Z * BlockGrid.Side);
        var fine = new float[nx * ny * nz];
        var cells = Grid.Each().ToArray();
        for (var i = 0; i < cells.Length; i++)
        {
            var (cx, cy, cz, size) = cells[i];
            float Slope(int axis)
            {
                int[] low = [cx, cy, cz], high = [cx, cy, cz];
                low[axis] -= 1;
                high[axis] += size;
                var (l, h) = (Grid.Find(low[0], low[1], low[2]), Grid.Find(high[0], high[1], high[2]));
                var (from, to) = (l < 0 ? 0 : -(size + cells[l].Size) / 2f, h < 0 ? 0 : (size + cells[h].Size) / 2f);
                return to > from ? ((h < 0 ? values[i] : values[h]) - (l < 0 ? values[i] : values[l])) / (to - from) : 0;
            }
            var (sx, sy, sz) = size == 1 ? (0f, 0f, 0f) : (Slope(0), Slope(1), Slope(2));
            for (var z = 0; z < size; z++)
                for (var y = 0; y < size; y++)
                    for (var x = 0; x < size; x++)
                        fine[((cz + z) * ny + cy + y) * nx + cx + x] = values[i] + sx * (x - (size - 1) / 2f) + sy * (y - (size - 1) / 2f) + sz * (z - (size - 1) / 2f);
        }
        return fine;
    }

    /// <summary>to = stage == 0 ? p + dt L(p) : (start + p + dt L(p)) / 2。L は面を通る量の差し引き ÷ 体積。</summary>
    private static void StageKernel(Index1D block, BlockPoisson.Layout g, Spin spin, ArrayView<float> p, ArrayView<float> start, ArrayView<float> to, float dt, float second)
    {
        var l = g.Depth[block];
        var (n, size) = (BlockGrid.Side >> l, 1 << l);
        int bx = block % g.X * BlockGrid.Side, by = block / g.X % g.Y * BlockGrid.Side, bz = block / (g.X * g.Y) * BlockGrid.Side;
        var i = g.First[block];
        for (var cz = 0; cz < n; cz++)
        for (var cy = 0; cy < n; cy++)
        for (var cx = 0; cx < n; cx++, i++)
        {
            int x = bx + cx * size, y = by + cy * size, z = bz + cz * size;
            var total = 0f;
            // y の向きには流れない。
            for (var side = 0; side < 4; side++)
            {
                var axis = side < 2 ? 0 : 2;
                var way = side % 2 * 2 - 1;
                var step = way > 0 ? size : -1;
                var found = g.Find(x + (axis == 0 ? step : 0), y, z + (axis == 2 ? step : 0), out var other);
                if (found < 0)
                    continue;
                var parts = other < size ? 2 : 1;
                var width = size / parts;
                for (var k = 0; k < parts * parts; k++)
                {
                    // 面の小片の中心。
                    var along = (axis == 0 ? z : x) + (k % parts + 0.5f) * width;
                    var height = y + (k / parts + 0.5f) * width;
                    var at = (axis == 0 ? x : z) + (way > 0 ? size : 0);
                    float fx = axis == 0 ? at : along, fz = axis == 0 ? along : at;
                    var speed = axis == 0 ? -spin.Rate * (fz - spin.Z) : spin.Rate * (fx - spin.X);
                    var n2 = found;
                    if (parts == 2)
                        n2 = axis == 0 ? g.Find(x + step, y + (k / parts) * width, z + (k % parts) * width, out _) : g.Find(x + (k % parts) * width, y + (k / parts) * width, z + step, out _);
                    var outward = speed * way;
                    var from = outward > 0 ? i : n2;
                    var length = outward > 0 ? size : other;
                    int ux = x, uy = y, uz = z;
                    if (outward <= 0)
                    {
                        // 風上の格子の角。
                        ux = axis == 0 ? (way > 0 ? x + size : x - other) : (int)fx / other * other;
                        uz = axis == 2 ? (way > 0 ? z + size : z - other) : (int)fz / other * other;
                        uy = (int)height / other * other;
                    }
                    var value = p[from]
                        + BlockPoisson.Slope(g, p, from, ux, uy, uz, length, 0) * (fx - (ux + length * 0.5f))
                        + BlockPoisson.Slope(g, p, from, ux, uy, uz, length, 1) * (height - (uy + length * 0.5f))
                        + BlockPoisson.Slope(g, p, from, ux, uy, uz, length, 2) * (fz - (uz + length * 0.5f));
                    total -= outward * value * width * width;
                }
            }
            var moved = p[i] + dt * total / (size * size * size);
            to[i] = second == 0 ? moved : 0.5f * (start[i] + moved);
        }
    }

    public void Dispose()
    {
        foreach (var d in new IDisposable[] { first, depth, open, sink, q, half, next })
            d.Dispose();
    }
}
