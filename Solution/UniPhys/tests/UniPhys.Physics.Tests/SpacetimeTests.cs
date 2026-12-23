using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;
using UniPhys.Physics.Fields;
using UniPhys.Physics.Validation;

namespace UniPhys.Physics.Tests;

/// <summary>アインシュタイン方程式の時間発展。合格とする差は docs/plan/M9.md の値。</summary>
public sealed class SpacetimeTests : IDisposable
{
    private const double sun = 1.988409870698051e30;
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
        using var solver = new SpacetimeSolver(Accelerator, new(64, 0.12, 30, 1.5, true, true, true), SpacetimeScenarios.Holes((1, Vector3D.Zero)));
        solver.Advance(40);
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

    /// <summary>平らな時空は、曲がった座標で、曲がった時刻の面に沿って見ても、曲がりが無い。式のどの項の係数や符号を間違えても、4次で 0 に近づかない。</summary>
    [Fact]
    public void Flat_spacetime_stays_flat_in_curved_coordinates()
    {
        double[] Leftover(int cells)
        {
            const double half = 2.4;
            using var solver = new SpacetimeSolver(Accelerator, new(cells, 2 * half / cells, half), Bent, smoothing: 0, damping: 0);
            solver.Advance(0.2);
            var (state, waves) = (solver.Read(), solver.Waves());
            var (theta, wave) = (0.0, 0.0);
            var (from, to) = (cells / 2 - cells / 8, cells / 2 + cells / 8);
            for (var k = from; k < to; k++)
                for (var j = from; j < to; j++)
                    for (var i = from; i < to; i++)
                        (theta, wave) = (Math.Max(theta, Math.Abs(state(i, j, k).Theta)), Math.Max(wave, Math.Abs(waves(i, j, k).Plus)));
            return [theta, wave];
        }
        var (coarse, fine) = (Leftover(24), Leftover(48));
        for (var i = 0; i < 2; i++)
            Assert.InRange(coarse[i] / fine[i], 8, 40);
    }

    /// <summary>平らな時空の中の、時刻 t = H(x, y, z) の面。γ = δ − ∂H∂H、K = −W ∂∂H、W = 1/√(1 − |∂H|²)。</summary>
    private static SpacetimePoint Bent(Vector3D p)
    {
        // H は、正弦波の和。
        (double Height, double[] Wave, double Phase)[] waves = [(0.12, [1.3, 0.7, -0.9], 0), (0.1, [0.8, -1.1, 0.6], 0.3)];
        var (slope, bend) = (new double[3], new double[3, 3]);
        foreach (var (height, wave, phase) in waves)
        {
            var angle = wave[0] * p.X + wave[1] * p.Y + wave[2] * p.Z + phase;
            for (var i = 0; i < 3; i++)
            {
                slope[i] += height * wave[i] * Math.Cos(angle);
                for (var j = 0; j < 3; j++)
                    bend[i, j] -= height * wave[i] * wave[j] * Math.Sin(angle);
            }
        }
        var swift = 1 / Math.Sqrt(1 - slope.Sum(s => s * s));
        var shrink = Math.Pow(swift, 2.0 / 3);
        var trace = 0.0;
        for (var i = 0; i < 3; i++)
            for (var j = 0; j < 3; j++)
                trace -= swift * bend[i, j] * ((i == j ? 1 : 0) + swift * swift * slope[i] * slope[j]);
        double Metric(int i, int j) => (i == j ? 1 : 0) - slope[i] * slope[j];
        double[] Parts(Func<int, int, double> of) => [of(0, 0), of(0, 1), of(0, 2), of(1, 1), of(1, 2), of(2, 2)];
        return new(shrink, Parts((i, j) => shrink * Metric(i, j)), 1 + 0.1 * Math.Sin(p.X - p.Y),
            new(0.1 * Math.Sin(p.Y + p.Z), 0.1 * Math.Cos(p.X), 0.05 * Math.Sin(p.X - p.Z)), trace,
            Parts((i, j) => shrink * (-swift * bend[i, j] - Metric(i, j) * trace / 3)), 0);
    }

    /// <summary>止まって始まる同じ重さの2つは、1つの、回らないブラックホールになる。</summary>
    [Fact]
    public void Two_holes_at_rest_merge_into_one_without_spin()
    {
        var id = new Guid(1, 0, 0, new byte[8]);
        SceneEdit Set(string key, PropertyValue value) => new SceneEdit.SetProperty(id, TraitKeys.Merger, key, value);
        var scene = SceneEditor.Apply(Scene.Create(SceneScale.Macro), new SceneEdit.Batch([new SceneEdit.AddObject(id, "ブラックホール", null, [TraitKeys.Merger]),
            Set("first", new PropertyValue.Real(30 * sun)), Set("second", new PropertyValue.Real(30 * sun)), Set("apart", new PropertyValue.Real(2.5)), Set("motion", new PropertyValue.Text("still")), Set("grid", new PropertyValue.Text("coarse")), Set("display", new PropertyValue.Text("sky"))])).Scene;
        using var world = new MergerWorld(scene, Accelerator);
        MergerReport Report() => world.Look().Bodies[id].Merger!;
        WarpedSpace Warp() => world.Look().Surfaces[id].Warp!;
        // 動かす前の見え方は、計算の始めの時空と同じ。
        var still = MergerWorld.Still((SceneObject)scene.Nodes[id], scene.WorldPose(id))!.Warp!;
        Assert.All(still.Frames[0].Values.Zip(Warp().Frames[0].Values), v => Assert.Equal(v.First, v.Second, 1e-4f));
        Assert.InRange(Report().First!.Value / sun, 28.5, 31.5);
        for (var i = 0; i < 150 && Report().Whole is null; i++)
            for (var k = 0; k < 10; k++)
                world.Step();
        // できたばかりの地平面は、まわりを吸い込んで大きくなる。落ち着くまで待つ。
        for (var i = 0; i < 160; i++)
            world.Step();
        // 光が通り抜ける時間の分までを、間をあけずにためている。
        var (space, frames) = (Warp(), Warp().Frames);
        Assert.InRange(frames[^1].Time - frames[0].Time, 10, 2 * space.Reach + 12);
        Assert.All(frames.Zip(frames.Skip(1)), f => Assert.InRange(f.Second.Time - f.First.Time, 0.2, 0.8));
        Assert.InRange(frames[^1].Time - space.Passing, space.Reach, space.Reach + 6);
        // 引き合うエネルギーの分だけ、始めから2つの質量の和より軽い。波になるのは 0.1% ほどなので、残りは計算の誤差。
        var (whole, lost) = (Report().Whole!.Value, Report().Lost!.Value);
        Assert.InRange((whole + lost) / (60 * sun), 0.88, 0.92);
        Assert.InRange(whole / (whole + lost), 0.99, 1.002);
        Assert.InRange(Report().Turn!.Value, -0.02, 0.02);
        Assert.Null(world.Halt);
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
