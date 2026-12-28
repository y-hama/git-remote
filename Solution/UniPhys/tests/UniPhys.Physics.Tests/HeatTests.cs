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
        new(devices.AcceleratorFor(DeviceRole.Physics), [new(grid, material, temperature, outside)]);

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
            var at = low * Math.Sqrt(3) / 2 * grid.Cell.X / radius;
            expected += 4 * (Math.Sin(low) - low * Math.Cos(low)) / (2 * low - Math.Sin(2 * low)) * Math.Exp(-low * low * fourier) * Math.Sin(at) / at;
        }
        Assert.Equal(expected, (ball.Temperatures(0)[grid.Index(cells / 2, cells / 2, cells / 2)] - 300) / 100, 0.01);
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
        double Moved() => body.Temperatures().Max();
        var hottest = Moved();
        for (var n = 0; n < 1000; n++)
            body.Step(0.5);
        Assert.True(Moved() < hottest - 100);
        // 高温の半分から低温の半分へ、温度差の半分だけ熱が移る。
        Assert.InRange(Math.Abs(body.Heat()) / (body.Capacity / 2 * 350), 0, 1e-4);
    }

    /// <summary>触れ合う2つの物体は、1つの物を2色に塗り分けた時と同じように熱を伝える。触れた面からは、外へ熱が出ない。</summary>
    [Fact]
    public void Bodies_in_contact_conduct_like_one_piece()
    {
        const int cells = 24;
        const double size = 0.005;
        var outside = new HeatSurroundings(300, 50);
        HeatBody Bar(int length, HeatMaterial material, double temperature) => new(new(length, 3, 3, size), _ => material, _ => temperature, outside);
        using var one = Solver(new(cells, 3, 3, size), p => p.X < cells / 2 * size ? Copper : Glass, p => p.X < cells / 2 * size ? 400 : 300, outside);
        using var two = new HeatSolver<float, Fp32>(devices.AcceleratorFor(DeviceRole.Physics), [Bar(cells / 2, Copper, 400), Bar(cells / 2, Glass, 300)]);
        two.Touch([.. Enumerable.Range(0, 9).Select(k => (two.Find(0, new Vector3D(cells / 2 - 0.5, k % 3 + 0.5, k / 3 + 0.5) * size), two.Find(1, new Vector3D(0.5, k % 3 + 0.5, k / 3 + 0.5) * size), size * size))]);
        for (var n = 0; n < 50; n++)
        {
            one.Step(5);
            two.Step(5);
        }
        var (whole, halves) = (one.Temperatures(0), two.Temperatures(0).Concat(two.Temperatures(1)).ToArray());
        for (var x = 0; x < cells; x++)
            Assert.Equal(whole[cells * 4 + x], halves[x < cells / 2 ? cells / 2 * 4 + x : cells / 2 * 9 + cells / 2 * 4 + x - cells / 2], 0.02);
        Assert.InRange(whole[cells * 4 + cells / 2 + 1], 305, 395);
    }

    /// <summary>格子に沿った箱も、斜めに切った箱も、表面の面積が合う。</summary>
    [Fact]
    public void Surface_area_of_a_shape_is_right()
    {
        double Area(HeatGrid grid, Func<Vector3D, bool> inside) => new HeatShape(new(grid, p => inside(p) ? Iron : null, _ => 300, default)).Patches.Sum(p => p.Area);
        Assert.Equal(2 * (6 * 4 + 4 * 2 + 2 * 6), Area(new(12, 5, 7, new Vector3D(6 / 12.0, 4 / 5.0, 2 / 7.0)), p => p.X > 0 && p.X < 6 && p.Y > 0 && p.Y < 4 && p.Z > 0 && p.Z < 2), 1e-6);
        Assert.InRange(Area(new(20, 20, 20, 0.11), p => (p - Vector3D.One * 1.1).Length < 1) / (4 * Math.PI), 0.985, 1.01);
        var turn = QuaternionD.FromAxisAngle(new Vector3D(1, 2, 3).Normalized(), 0.5);
        // 辺を含む格子では、2つの面を1つの平らな面とみなす分だけ足りない。
        Assert.InRange(Area(new(24, 24, 24, 0.15), p => turn.Rotate(p - Vector3D.One * 1.8) is var q && Math.Max(Math.Abs(q.X), Math.Max(Math.Abs(q.Y), Math.Abs(q.Z))) < 1) / 24, 0.93, 1.02);
    }

    /// <summary>加えた熱は、すべて物体の熱になる。</summary>
    [Fact]
    public void Heat_that_is_added_stays_in_the_body()
    {
        using var body = Solver(new(6, 6, 6, 0.01), _ => Iron, _ => 300);
        body.Add(body.Find(0, new(0.005, 0.005, 0.005)), 1000);
        for (var n = 0; n < 20; n++)
            body.Step(0.1);
        Assert.Equal(1000, body.Heat(), 0.1);
        Assert.Equal(300 + 1000 / body.Capacity, body.MeanTemperature(), 1e-3);
    }

    /// <summary>
    /// 端の温度を急に変えると、融ける（凍る）境目が、時間の平方根に比例して進む（ノイマンの解。基準 J-8）。
    /// </summary>
    /// <param name="wall">端の温度と、始めの温度の、融ける温度からの差。</param>
    [Theory]
    [InlineData(20, 0)]
    [InlineData(40, -20)]
    [InlineData(-20, 10)]
    public void Melting_front_advances_as_in_the_stefan_problem(double wall, double start)
    {
        // 境目が25格子進むまで。熱が反対の端に届かない長さにする。
        const int cells = 200;
        const double size = 1e-4, melting = 273.15;
        var ice = new HeatMaterial(917, 2.2, 2100) { Melting = melting, Latent = 334e3 };
        // 端は、いくら熱を出しても温度の変わらない、薄い層で表す。
        var plate = new HeatMaterial(1e9, 1e6, 1e6);
        using var bar = Solver(new(cells + 1, 1, 1, size), p => p.X < size ? plate : ice, p => melting + (p.X < size ? wall : start));
        var root = Root();
        var time = Math.Pow(25 * size / (2 * root), 2) / ice.Diffusivity;
        const int steps = 100;
        for (var n = 0; n < steps; n++)
            bar.Step(time / steps);
        var melted = bar.Melted().Skip(1).Sum() * size;
        var front = wall > 0 ? melted : cells * size - melted;
        Assert.InRange(front / (2 * root * Math.Sqrt(ice.Diffusivity * time)), 0.98, 1.02);

        // λ√π = Ste₁ e^(−λ²)/erf λ − Ste₂ e^(−λ²)/erfc λ
        double Root()
        {
            var (near, far) = (ice.Capacity * Math.Abs(wall) / ice.Latent, ice.Capacity * Math.Abs(start) / ice.Latent);
            double low = 1e-6, high = 3;
            for (var k = 0; k < 60; k++)
            {
                var x = (low + high) / 2;
                var pull = Math.Exp(-x * x) * (near / Erf(x) - far / (1 - Erf(x))) - x * Math.Sqrt(Math.PI);
                if (pull > 0) low = x; else high = x;
            }
            return low;
        }

        static double Erf(double x) => 2 / Math.Sqrt(Math.PI) * Enumerable.Range(0, 400).Sum(i => Math.Exp(-Math.Pow((i + 0.5) / 400 * x, 2))) * x / 400;
    }

    /// <summary>
    /// 1ステップの間に融ける境目がいくつもの格子を越えるほど長いステップでも、温度が大きく外れない
    /// （定まらない時に分けて解き直さないと、100 K 以上外れた）。
    /// </summary>
    [Fact]
    public void A_step_much_longer_than_the_time_of_a_cell_still_melts_correctly()
    {
        const int cells = 400, steps = 12;
        const double size = 5e-5, melting = 273.15;
        var ice = new HeatMaterial(917, 2.2, 2100) { Melting = melting, Latent = 334e3 };
        var plate = new HeatMaterial(1e9, 1e6, 1e6);
        using var bar = Solver(new(cells + 1, 1, 1, size), p => p.X < size ? plate : ice, p => melting + (p.X < size ? 40 : -20));
        for (var n = 0; n < steps; n++)
            bar.Step(2200.0 / steps);
        // 温度は、温かい端と冷たい端の温度の間にあり、端から遠ざかるほど下がる。
        var found = bar.Temperatures().Skip(1).ToArray();
        Assert.All(found, t => Assert.InRange(t, melting - 20.5, melting + 40.5));
        Assert.All(found.Zip(found.Skip(1)), pair => Assert.True(pair.First >= pair.Second - 0.5, $"{pair.First} {pair.Second}"));
        Assert.Equal(0, bar.Unfinished);
    }

    /// <summary>断熱した中では、融けても熱の総量は変わらず、氷と水が混ざれば、どちらかが無くなるまで融ける温度になる。</summary>
    [Fact]
    public void Melting_keeps_the_heat()
    {
        const int cells = 20;
        var ice = new HeatMaterial(917, 2.2, 2100) { Melting = 273.15, Latent = 334e3 };
        using var block = Solver(new(cells, 4, 4, 2.5e-4), _ => ice, p => p.X < 0.0025 ? 253.15 : 333.15);
        var before = block.Heat();
        for (var n = 0; n < 400; n++)
            block.Step(0.5);
        // 半分が 60 K 熱い液体、半分が 20 K 冷たい固体。余った熱は 40 K 分なので、固体の一部が融ける。
        var expected = 0.5 + 0.5 * 40 * ice.Capacity / ice.Latent;
        Assert.InRange(Math.Abs(block.Heat() - before) / (0.5 * 60 * ice.Capacity * 917 * cells * 16 * Math.Pow(2.5e-4, 3)), 0, 1e-4);
        Assert.All(block.Temperatures(), t => Assert.Equal(273.15, t, 0.2));
        Assert.Equal(expected, block.Melted().Average(), 0.003);
    }
}
