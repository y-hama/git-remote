using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>固体の熱伝導と放熱（M4 の J-1〜J-5）。</summary>
public sealed class HeatTests : IDisposable
{
    private static readonly HeatMaterial Iron = new(7870, 80, 450), Copper = new(8960, 400, 385), Glass = new(2500, 1, 800);

    private readonly ComputeDevices devices = new(cpuOnly: true);

    public void Dispose() => devices.Dispose();

    private HeatSolver<float, Fp32> Solver(HeatGrid grid, Func<Vector3D, HeatMaterial?> material, Func<Vector3D, double> temperature, HeatSurroundings outside = default) =>
        new(devices.AcceleratorFor(DeviceRole.Physics), grid, material, temperature, outside);

    [Fact]
    public void Uneven_temperature_in_a_plate_fades_as_in_theory()
    {
        const int cells = 32;
        const double length = 0.1;
        using var plate = Solver(new(cells, 2, 2, length / cells), _ => Iron, p => 300 + 10 * Math.Cos(Math.PI * p.X / length));
        var rate = Iron.Diffusivity * Math.Pow(Math.PI / length, 2);
        for (var n = 0; n < 50; n++)
            plate.Step(1 / rate / 50);
        var warm = plate.Temperatures();
        // 初めの形と重ね合わせて、残った大きさを求める。
        var left = Enumerable.Range(0, cells).Sum(i => (warm[i] - 300) * Math.Cos(Math.PI * (i + 0.5) / cells)) * 2 / cells / 10;
        Assert.InRange(-Math.Log(left), 0.995, 1.005);
    }

    [Theory]
    [InlineData(0.2)]
    [InlineData(1)]
    public void Ball_cooling_from_its_surface_follows_the_exact_series(double fourier)
    {
        const double radius = 0.05, biot = 2;
        const int cells = 20;
        var grid = new HeatGrid(cells, cells, cells, 2.2 * radius / cells);
        var middle = Vector3D.One * (1.1 * radius);
        using var ball = Solver(grid, p => (p - middle).Length < radius ? Glass : null, _ => 400, new(300, biot * Glass.Conductivity / radius));
        var time = fourier * radius * radius / Glass.Diffusivity;
        for (var n = 0; n < 40; n++)
            ball.Step(time / 40);
        var expected = 0.0;
        for (var n = 0; n < 20; n++)
        {
            // 1 − λ cot λ = Bi の、n 番目の解。
            double low = n * Math.PI + 1e-9, high = (n + 1) * Math.PI - 1e-9;
            for (var k = 0; k < 60; k++)
            {
                var root = (low + high) / 2;
                if (1 - root / Math.Tan(root) < biot) low = root; else high = root;
            }
            // 中心を囲む8つの格子の、中心からの距離での値。
            var at = low * Math.Sqrt(3) / 2 * grid.CellSize / radius;
            expected += 4 * (Math.Sin(low) - low * Math.Cos(low)) / (2 * low - Math.Sin(2 * low)) * Math.Exp(-low * low * fourier) * Math.Sin(at) / at;
        }
        Assert.Equal(expected, (ball.Temperatures()[grid.Index(cells / 2, cells / 2, cells / 2)] - 300) / 100, 0.01);
    }

    [Fact]
    public void Touching_bodies_share_the_temperature_of_theory()
    {
        const int cells = 128;
        const double size = 0.001;
        using var pair = Solver(new(cells, 1, 1, size), p => p.X < cells / 2 * size ? Copper : Iron, p => p.X < cells / 2 * size ? 400 : 300);
        // 端まで熱が届かないうちに比べる。
        var time = Math.Pow(cells / 2 * size / 4, 2) / Copper.Diffusivity;
        for (var n = 0; n < 100; n++)
            pair.Step(time / 100);
        var warm = pair.Temperatures();
        static double Pull(HeatMaterial m) => Math.Sqrt(m.Conductivity * m.Density * m.Capacity);
        var expected = (Pull(Copper) * 400 + Pull(Iron) * 300) / (Pull(Copper) + Pull(Iron));
        // 境目の両側の格子から、流れる熱が等しくなる面の温度を求める。
        var touching = (Copper.Conductivity * warm[cells / 2 - 1] + Iron.Conductivity * warm[cells / 2]) / (Copper.Conductivity + Iron.Conductivity);
        Assert.Equal(expected, touching, 1.0);
    }

    [Fact]
    public void Small_ball_cools_by_radiation_as_in_theory()
    {
        const double radius = 0.005;
        const int cells = 12;
        var shiny = Copper with { Emissivity = 0.8 };
        var middle = Vector3D.One * (1.1 * radius);
        using var ball = Solver(new(cells, cells, cells, 2.2 * radius / cells), p => (p - middle).Length < radius ? shiny : null, _ => 1000);
        // T⁻³ = T₀⁻³ + 9εσt/(ρcR)。
        var pace = 9 * shiny.Emissivity * HeatMaterial.Radiation / (shiny.Density * shiny.Capacity * radius);
        var time = 7 * 1e-9 / pace;
        for (var n = 0; n < 100; n++)
            ball.Step(time / 100);
        // 初めの温度の半分まで冷える。
        Assert.InRange(ball.MeanTemperature() / 500, 0.995, 1.005);
    }

    [Fact]
    public void Heat_is_kept_in_an_insulated_body()
    {
        const int cells = 16;
        var middle = Vector3D.One * 0.05;
        using var body = Solver(new(cells, cells, cells, 0.1 / cells), p => (p - middle).Length < 0.045 ? p.X < 0.05 ? Iron : Glass : null, p => p.Y < 0.05 ? 1000 : 300);
        double Moved() => body.Temperatures().Where(double.IsFinite).Max();
        var hottest = Moved();
        for (var n = 0; n < 1000; n++)
            body.Step(0.5);
        Assert.True(Moved() < hottest - 100);
        // 高温の半分から低温の半分へ、温度差の半分だけ熱が移る。
        Assert.InRange(Math.Abs(body.Heat()) / (body.Capacity / 2 * 350), 0, 1e-4);
    }
}
