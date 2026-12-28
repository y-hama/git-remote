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
}
