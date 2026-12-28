using UniPhys.Compute;
using UniPhys.Core;
using UniPhys.Physics.Continuum;

namespace UniPhys.Physics.Tests;

/// <summary>温度で変わる熱伝導率と比熱（D-316）。</summary>
public sealed class HeatCurveTests : IDisposable
{
    private readonly ComputeDevices devices = new(cpuOnly: true);
    public void Dispose() => devices.Dispose();

    private static readonly HeatMaterial Stuff = new(1000, 100, 500);

    private HeatSolver<float, Fp32> Bar(int cells, double length, HeatCurves curves, Func<Vector3D, double> temperature) =>
        new(devices.AcceleratorFor(DeviceRole.Physics), [new HeatBody(new(cells, 1, 1, new Vector3D(length / cells, 0.01, 0.01)), _ => Stuff, temperature, default) { Curves = curves }]);

    [Fact]
    public void Integral_and_its_inverse_agree()
    {
        var curve = new HeatCurve([(100, 200), (300, 400), (500, 300)]);
        foreach (var (from, to) in new[] { (50.0, 80.0), (80.0, 420), (450, 120.0), (290, 700), (600, 40) })
            Assert.Equal(to, curve.Raise(from, curve.Integral(from, to)), 9);
        Assert.Equal(60000, curve.Integral(100, 300), 9);
    }

    [Fact]
    public void Heat_is_kept_when_the_capacity_changes_with_temperature()
    {
        // 比熱が 300 K の 500 から 600 K の 1000 へ、2倍になる。
        var capacity = new HeatCurve([(300, 500), (600, 1000)]);
        using var bar = Bar(16, 0.1, new(300, null, capacity), p => p.X < 0.05 ? 600 : 300);
        for (var n = 0; n < 200; n++)
            bar.Step(1);
        // 熱が同じなので、∫c dT が半分ずつになる温度に落ち着く。一定の比熱なら 450 K になる所。
        var expected = capacity.Raise(300, capacity.Integral(300, 600) / 2);
        Assert.InRange(expected, 474, 476);
        Assert.All(bar.Temperatures(0), t => Assert.InRange(t, expected - 0.05, expected + 0.05));
    }

    [Fact]
    public void Heat_added_from_outside_is_stored_as_the_integral_of_the_capacity()
    {
        var capacity = new HeatCurve([(300, 500), (600, 1000)]);
        using var bar = Bar(1, 0.01, new(300, null, capacity), _ => 300);
        var mass = 1000 * 0.01 * 0.01 * 0.01;
        for (var n = 0; n < 100; n++)
        {
            bar.Add(0, mass * capacity.Integral(300, 500) / 100);
            bar.Step(1);
        }
        Assert.InRange(bar.Temperatures(0)[0], 499.9, 500.1);
        Assert.InRange(bar.Heat() / (mass * capacity.Integral(300, 500)), 0.999, 1.001);
    }

    [Fact]
    public void Temperature_dependent_conduction_follows_a_fine_reference()
    {
        const double length = 0.1;
        var conductivity = new HeatCurve([(300, 100), (600, 400)]);
        using var bar = Bar(40, length, new(300, conductivity, null), p => p.X < length / 2 ? 600 : 300);
        const double time = 8;
        for (var n = 0; n < 160; n++)
            bar.Step(time / 160);
        // 同じ式を、4倍細かい格子と短い刻みで、直接解いた値。
        const int fine = 160;
        var width = length / fine;
        var t = Enumerable.Range(0, fine).Select(i => i < fine / 2 ? 600.0 : 300).ToArray();
        var steps = (int)Math.Ceiling(time / (0.2 * width * width * 1000 * 500 / 400));
        for (var n = 0; n < steps; n++)
        {
            var next = (double[])t.Clone();
            for (var i = 0; i + 1 < fine; i++)
            {
                var (a, b) = (conductivity.At(t[i]), conductivity.At(t[i + 1]));
                var flow = 2 * a * b / (a + b) * (t[i] - t[i + 1]) / width * (time / steps) / (1000 * 500 * width);
                (next[i], next[i + 1]) = (next[i] - flow, next[i + 1] + flow);
            }
            t = next;
        }
        var ours = bar.Temperatures(0);
        Console.WriteLine($"max error {Enumerable.Range(0, 40).Max(i => Math.Abs(ours[i] - (t[4 * i + 1] + t[4 * i + 2]) / 2)):F3} K, middle {(ours[19] + ours[20]) / 2:F1}");
        for (var i = 0; i < 40; i++)
        {
            var expected = (t[4 * i + 1] + t[4 * i + 2]) / 2;
            Assert.InRange(ours[i], expected - 1.5, expected + 1.5);
        }
        // 熱伝導率を初めの値（100）に固定した計算とは、大きく違う。
        using var constant = Bar(40, length, new(300, null, null), p => p.X < length / 2 ? 600 : 300);
        for (var n = 0; n < 160; n++)
            constant.Step(time / 160);
        var fixedValue = constant.Temperatures(0);
        Assert.True(Enumerable.Range(0, 40).Max(i => Math.Abs(ours[i] - fixedValue[i])) > 20);
    }
}
