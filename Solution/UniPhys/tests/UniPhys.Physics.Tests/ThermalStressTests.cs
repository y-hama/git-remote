using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>温度のむらによる伸びと応力（M4 の J-6）。</summary>
public sealed class ThermalStressTests : IDisposable
{
    private const double expansion = 1.2e-5;
    private static readonly ElasticMaterial steel = new(7850, 2e11, 0.3);

    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private ThermalStress<float, Fp32> Solid(HeatGrid grid, ElasticMaterial material, Func<Vector3D, bool>? inside = null, Func<Vector3D, Vector3D>? hold = null) =>
        new(devices.AcceleratorFor(DeviceRole.Physics), grid, [.. Enumerable.Range(0, grid.Cells).Select(i => inside is null ? 1 : Share(grid, i, inside))], material, expansion, hold);

    private static double Share(HeatGrid grid, int cell, Func<Vector3D, bool> inside)
    {
        const int parts = 6;
        var corner = new Vector3D(cell % grid.X, cell / grid.X % grid.Y, cell / (grid.X * grid.Y));
        return Enumerable.Range(0, parts * parts * parts).Count(k => inside(grid.At(corner + new Vector3D(k % parts + 0.5, k / parts % parts + 0.5, k / (parts * parts) + 0.5) * (1.0 / parts)))) / (double)(parts * parts * parts);
    }

    /// <summary>一様に温めた物は、線膨張率 × 温度の差だけ伸び、応力は生じない。</summary>
    [Theory]
    [InlineData(0.3)]
    [InlineData(0.49)]
    public void Free_body_grows_without_stress(double poisson)
    {
        var grid = new HeatGrid(20, 8, 6, new Vector3D(0.01, 0.012, 0.008));
        using var bar = Solid(grid, steel with { Poisson = poisson });
        bar.Solve([.. Enumerable.Repeat(50.0, grid.Cells)]);
        Assert.Equal(expansion * 50 * 0.2, bar.Moves[20].X - bar.Moves[0].X, expansion * 50 * 0.2 * 1e-3);
        Assert.InRange(bar.Highest() / (steel.Young * expansion * 50), 0, 2e-3);
    }

    /// <summary>両端を留めた棒は、伸びられない分だけ押し縮められ、−（ヤング率 × 線膨張率 × 温度の差）の応力がかかる。</summary>
    [Fact]
    public void Rod_held_at_both_ends_is_compressed_as_in_theory()
    {
        var grid = new HeatGrid(24, 6, 6, 0.01);
        using var rod = Solid(grid, steel, null, p => new(p.X < 1e-9 || p.X > 0.24 - 1e-9 ? 1 : 0, 0, 0));
        rod.Solve([.. Enumerable.Repeat(50.0, grid.Cells)]);
        foreach (var s in rod.Stresses)
        {
            Assert.Equal(-1, s.XX / (steel.Young * expansion * 50), 2e-3);
            Assert.Equal(0, s.YY / (steel.Young * expansion * 50), 2e-3);
        }
    }

    /// <summary>上ほど熱い棒は、応力が生じないまま、曲率 線膨張率 × 温度の勾配 の弧に反る。</summary>
    [Fact]
    public void Bar_that_is_hotter_on_top_bends_into_an_arc()
    {
        const double slope = 1000;
        double Left(int fine)
        {
            var grid = new HeatGrid(20 * fine, 2 * fine, 4 * fine, 0.01 / fine);
            using var bar = Solid(grid, steel);
            bar.Solve([.. Enumerable.Range(0, grid.Cells).Select(i => slope * (grid.Center(i).Z - 0.02))]);
            // 真ん中と両端の、高さの差。
            double Height(int x) => bar.Moves[(2 * fine * (2 * fine + 1) + fine) * (20 * fine + 1) + x].Z;
            var sag = Height(10 * fine) - (Height(0) + Height(20 * fine)) / 2;
            Assert.InRange(sag / (expansion * slope * 0.1 * 0.1 / 2), 0.99, 1.01);
            return bar.Highest() / (steel.Young * expansion * slope * 0.02);
        }
        // 残った応力は格子の粗さによるもので、細かくすると消えていく。
        var coarse = Left(2);
        Assert.InRange(coarse, 0, 0.03);
        Assert.InRange(Left(4) / coarse, 0, 0.6);
    }

    /// <summary>外側ほど熱い球の中心は、四方から引っ張られる。大きさは厳密解の 2αEθ/(5(1−ν))。θ は中心と表面の温度の差。</summary>
    [Fact]
    public void Centre_of_a_ball_with_a_hot_skin_is_pulled_apart()
    {
        const int cells = 24;
        const double radius = 0.05, hot = 100;
        var grid = new HeatGrid(cells, cells, cells, 2 * radius / cells);
        var middle = Vector3D.One * radius;
        using var ball = Solid(grid, steel, p => (p - middle).Length < radius);
        double[] warm = [.. Enumerable.Range(0, grid.Cells).Select(i => hot * Math.Pow((grid.Center(i) - middle).Length / radius, 2))];
        ball.Solve(warm);
        var pull = 2 * expansion * steel.Young * hot / (5 * (1 - steel.Poisson));
        var centre = ball.Stresses[grid.Index(cells / 2, cells / 2, cells / 2)];
        Assert.InRange(centre.Trace / 3 / pull, 0.97, 1.03);
        // 少しだけ温度を変えた時は、前の答えから始めて速く解ける。
        var first = ball.Iterations;
        ball.Solve([.. warm.Select(t => t * 1.001)]);
        Assert.InRange(ball.Iterations, 0, first / 2);
    }
}
