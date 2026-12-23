using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Fields;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>アインシュタイン方程式の時間発展。合格とする差は docs/plan/M9.md の値。</summary>
public sealed class SpacetimeTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private ILGPU.Runtime.Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    /// <summary>Q-1。</summary>
    [Fact]
    public void Weak_gravitational_wave_keeps_its_shape()
    {
        var (coarse, fine) = (SpacetimeScenarios.WaveError(Accelerator, 10), SpacetimeScenarios.WaveError(Accelerator, 20));
        Assert.InRange(coarse / fine, 8, 40);
        Assert.InRange(fine, 0, 0.02);
    }

    /// <summary>GPU と同じカーネルと、CPU でまとめて計算する道すじは、同じ答えになる。</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Wide_path_agrees_with_the_kernel(bool mirror)
    {
        var data = new PunctureData([new(0.5, new(0.1, 1.5, 0), new(0.1, 0, 0), new(0, 0, 0.1)), new(0.3, new(0, -2, 0))], 24);
        var grid = new SpacetimeGrid(20, 0.25, 10, 0, MirrorZ: mirror);
        using var wide = new SpacetimeSolver(Accelerator, grid, data.At);
        using var plain = new SpacetimeSolver(Accelerator, grid, data.At, wide: false);
        for (var i = 0; i < 4; i++)
        {
            wide.Step(0.05);
            plain.Step(0.05);
        }
        var (a, b) = (wide.Read(), plain.Read());
        for (var k = 0; k < grid.Count(mirror); k += 2)
            for (var j = 0; j < 20; j += 3)
                for (var i = 0; i < 20; i += 3)
                {
                    var (p, q) = (a(i, j, k), b(i, j, k));
                    Assert.Equal(q.Lapse, p.Lapse, 5);
                    Assert.Equal(q.Bend, p.Bend, 4);
                    Assert.Equal(q.Strain[1], p.Strain[1], 4);
                    Assert.Equal(q.Shape[4], p.Shape[4], 5);
                }
    }

    /// <summary>Q-2、Q-3。</summary>
    [Fact]
    public void Single_black_hole_settles_to_the_stationary_solution()
    {
        using var solver = new SpacetimeSolver(Accelerator, new(48, 0.14, 30, 1.5, true, true, true), SpacetimeScenarios.Holes((1, Vector3D.Zero)));
        solver.Advance(30);
        var space = solver.Snapshot();
        for (var x = 1.0; x < 4; x += 0.5)
        {
            var sample = space.Sample(new(x, 0, 0));
            Assert.InRange(space.Lapse(new(x, 0, 0)) / SpacetimeScenarios.SettledLapse(x * Math.Sqrt(sample.Metric[1, 1])), 0.99, 1.01);
        }
        var horizon = Horizon.Find(space, Vector3D.Zero, Horizon.Sphere(1.2));
        Assert.NotNull(horizon);
        Assert.InRange(horizon.Mass, 0.99, 1.01);
        Assert.InRange(horizon.Turn, -0.01, 0.01);
    }

    /// <summary>始めの時空は、曲がりの拘束を満たす。質量は、動きのエネルギーと引力の分だけ、係数の和からずれる。</summary>
    [Fact]
    public void Starting_data_settles_with_the_number_of_cells()
    {
        var (coarse, fine) = (new PunctureData(SpacetimeScenarios.Binary, 32), new PunctureData(SpacetimeScenarios.Binary, 48));
        Assert.InRange(coarse.Mass / fine.Mass, 0.99, 1.01);
        Assert.InRange(fine.Mass, 0.99, 1.02);
        // 離れて動く1つのブラックホールのエネルギーは √(m² + p²)。
        var moving = new PunctureData([new(1, Vector3D.Zero, new(0.2, 0, 0))]);
        Assert.InRange(moving.Mass, Math.Sqrt(moving.MassOf(0) * moving.MassOf(0) + 0.04) - 0.003, Math.Sqrt(moving.MassOf(0) * moving.MassOf(0) + 0.04) + 0.003);
    }
}
