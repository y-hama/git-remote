using UniPhys.Compute;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>まとまりごとに細かさを持つ格子のポアソン方程式。</summary>
public sealed class BlockPoissonTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    public void Dispose() => devices.Dispose();

    /// <summary>
    /// 水面の定常波。深さ 1、水平の波数 (k, k) の圧力は cos(kx) cos(kz) cosh(√2 k y) / cosh(√2 k)。
    /// 返すのは、水面の流束から求めた振動数の誤差と、格子の数。
    /// </summary>
    private (double Period, int Cells, int Iterations) Wave(Func<int, int, int, int> level, double k)
    {
        const int blocks = 8, n = blocks * BlockGrid.Side;
        const double h = 1.0 / n;
        var grid = new BlockGrid(blocks, blocks, blocks, level);
        using var solver = new BlockPoisson(devices.AcceleratorFor(DeviceRole.Physics), grid);
        var cells = grid.Each().ToArray();
        float[] surface = [.. cells.Select(c => (float)(Math.Cos(k * (c.X + c.Size / 2.0) * h) * Math.Cos(k * (c.Z + c.Size / 2.0) * h)))];
        var p = solver.Solve(new float[grid.Cells], surface);
        var (flux, norm) = (0.0, 0.0);
        for (var i = 0; i < cells.Length; i++)
        {
            var c = cells[i];
            if (c.Y + c.Size != n)
                continue;
            var area = c.Size * c.Size * h * h;
            flux += surface[i] * (surface[i] - p[i]) / (c.Size * h / 2) * area;
            norm += surface[i] * surface[i] * area;
        }
        var whole = Math.Sqrt(2) * k;
        return (Math.Abs(Math.Sqrt(flux / norm / (whole * Math.Tanh(whole))) - 1), grid.Cells, solver.Spent.Iterations);
    }

    /// <summary>深い所を粗くしても、振動数の誤差は一様に細かい格子と変わらず、解く反復も増えない。</summary>
    [Fact]
    public void Coarse_interior_keeps_the_accuracy_of_the_surface_wave()
    {
        const double k = 4 * Math.PI;
        var uniform = Wave((_, _, _) => 0, k);
        // 上の2層は最も細かく、深くなるほど粗くする。
        var graded = Wave((_, y, _) => y >= 6 ? 0 : y >= 4 ? 1 : y >= 2 ? 2 : 3, k);
        Assert.InRange(graded.Cells, 1, uniform.Cells / 2);
        Assert.InRange(graded.Period / uniform.Period, 0.9, 1.1);
        Assert.InRange(graded.Iterations, 1, uniform.Iterations + 6);
    }

    /// <summary>渦を含むでたらめな速度を、細かさの違う格子の上で発散の無い速度にする。運動エネルギーは増えず、2回目は何も変えない。</summary>
    [Fact]
    public void Projection_removes_divergence_without_adding_energy()
    {
        var random = new Random(1);
        var grid = new BlockGrid(4, 4, 4, (_, _, _) => random.Next(4));
        using var solver = new BlockPoisson(devices.AcceleratorFor(DeviceRole.Physics), grid);
        var faces = solver.Faces;
        float[] velocity = [.. faces.Select(_ => random.NextSingle() - 0.5f)];
        var sizes = grid.Each().Select(c => c.Size).ToArray();
        // 面の受け持つ体積は、面積 × 両側の中心の距離。
        double Energy() => faces.Select((f, i) => velocity[i] * (double)velocity[i] * f.Area * (f.High < 0 ? sizes[f.Low] : sizes[f.Low] + sizes[f.High]) / 2.0).Sum();
        double Divergence()
        {
            var out_ = new double[grid.Cells];
            for (var i = 0; i < faces.Count; i++)
            {
                out_[faces[i].Low] += faces[i].Area * velocity[i];
                if (faces[i].High >= 0)
                    out_[faces[i].High] -= faces[i].Area * velocity[i];
            }
            return Math.Sqrt(out_.Sum(v => v * v));
        }
        var (energy, divergence) = (Energy(), Divergence());
        solver.Project(velocity);
        Assert.InRange(Divergence() / divergence, 0, 1e-4);
        Assert.InRange(Energy() / energy, 0, 1);
        var once = (float[])velocity.Clone();
        solver.Project(velocity);
        Assert.InRange(velocity.Zip(once, (a, b) => Math.Abs(a - b)).Max(), 0, 1e-3f);
    }

    /// <summary>格子の面に合わない高さの水面でも、水の中の圧力は合い、深い所を粗くしても変わらない。</summary>
    [Fact]
    public void Surface_between_cells_keeps_its_accuracy_with_a_coarse_interior()
    {
        const int blocks = 8, n = blocks * BlockGrid.Side;
        const double h = 1.0 / n, level = 0.8, k = 2 * Math.PI;
        double Wave(Func<int, int, int, int> depth)
        {
            var grid = new BlockGrid(blocks, blocks, blocks, depth);
            using var solver = new BlockPoisson(devices.AcceleratorFor(DeviceRole.Physics), grid);
            var cells = grid.Each().ToArray();
            var (open, sink, value) = (new float[6 * grid.Cells], new float[grid.Cells], new float[grid.Cells]);
            bool Wet((int X, int Y, int Z, int Size) c) => (c.Y + c.Size / 2.0) * h < level;
            for (var i = 0; i < cells.Length; i++)
            {
                var c = cells[i];
                if (!Wet(c))
                {
                    sink[i] = 1;
                    continue;
                }
                for (var side = 0; side < 6; side++)
                    open[6 * i + side] = 1;
                var above = (c.Y + c.Size * 1.5) * h;
                if (above >= level)
                {
                    open[6 * i + 3] = 0;
                    sink[i] = (float)(c.Size * c.Size / ((level / h) - (c.Y + c.Size / 2.0)));
                    value[i] = (float)(Math.Cos(k * (c.X + c.Size / 2.0) * h) * Math.Cos(k * (c.Z + c.Size / 2.0) * h));
                }
            }
            solver.SetSurface(open, sink);
            var p = solver.Solve(new float[grid.Cells], value);
            // 水の中の圧力を理論と比べる（二乗平均の相対誤差）。
            var whole = Math.Sqrt(2) * k;
            var (error, norm) = (0.0, 0.0);
            for (var i = 0; i < cells.Length; i++)
            {
                var c = cells[i];
                if (!Wet(c))
                    continue;
                double At(int from) => (from + c.Size / 2.0) * h;
                var exact = Math.Cos(k * At(c.X)) * Math.Cos(k * At(c.Z)) * Math.Cosh(whole * At(c.Y)) / Math.Cosh(whole * level);
                var volume = Math.Pow(c.Size, 3);
                error += (p[i] - exact) * (p[i] - exact) * volume;
                norm += exact * exact * volume;
            }
            return Math.Sqrt(error / norm);
        }
        var uniform = Wave((_, _, _) => 0);
        var graded = Wave((_, y, _) => y >= 4 ? 0 : y >= 2 ? 1 : 2);
        Assert.InRange(uniform, 0, 0.005);
        Assert.InRange(graded, 0, 1.5 * uniform);
    }
}
