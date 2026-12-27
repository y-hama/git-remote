using ILGPU;
using ILGPU.Runtime;
using UniPhys.Compute;
using UniPhys.Physics;

namespace UniPhys.Learning.Tests;

public sealed class NetworkTests : IDisposable
{
    private readonly ComputeDevices devices = new();
    private Accelerator Accelerator => devices.AcceleratorFor(DeviceRole.Physics);

    public void Dispose() => devices.Dispose();

    private static NetworkShape Shape(bool image) => image
        ? new(3, [9, 7], 2, new(2, 9, 8), [new(4, 3, 2), new(3, 2, 1)])
        : new(5, [9, 7], 2);

    /// <summary>勾配を、重みを少し変えた時の損失の変わり方と比べる（docs/plan/M10.md の L-2）。</summary>
    [Theory]
    [InlineData(false, false)]
    [InlineData(false, true)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void Gradient_matches_the_numerical_one(bool image, bool kernel)
    {
        const int rows = 6;
        var random = new Random(4);
        var algebra = new Algebra<double, Fp64>(Accelerator, kernel);
        using var network = new Network<double, Fp64>(Accelerator, algebra, Shape(image), 1);
        using var work = network.Prepare(rows, true);
        var width = network.Shape.Inputs + 1;
        using var input = Accelerator.Allocate1D(Enumerable.Range(0, rows * width).Select(i => i % width == width - 1 ? 1 : random.NextDouble() * 2 - 1).ToArray());
        var factors = Enumerable.Range(0, rows * 2).Select(_ => random.NextDouble() * 2 - 1).ToArray();
        // 損失 = Σ f y + y²/2 なので、出力での微分は f + y。
        double Loss() => network.Forward(work, input.View, rows).GetAsArray().Zip(factors, (y, f) => f * y + y * y / 2).Sum();
        Loss();
        work.OutputSlope.CopyFromCPU(work.Output.GetAsArray().Zip(factors, (y, f) => f + y).ToArray());
        network.Backward(work, rows);
        var found = network.Gradients.GetAsArray();
        var weights = network.Weights.GetAsArray();
        var numerical = new double[weights.Length];
        const double shift = 1e-5;
        for (var i = 0; i < weights.Length; i++)
        {
            var kept = weights[i];
            weights[i] = kept + shift;
            network.Weights.CopyFromCPU(weights);
            var high = Loss();
            weights[i] = kept - shift;
            network.Weights.CopyFromCPU(weights);
            numerical[i] = (high - Loss()) / (2 * shift);
            weights[i] = kept;
        }
        var size = Math.Sqrt(numerical.Average(g => g * g));
        Assert.True(size > 0.01);
        for (var i = 0; i < weights.Length; i++)
            Assert.InRange(found[i] - numerical[i], -1e-5 * size, 1e-5 * size);
    }

    /// <summary>入力で微分した値も、数値で微分した値と一致する。SAC が、行動の良し悪しを知るのに使う。</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Input_gradient_matches_the_numerical_one(bool kernel)
    {
        const int rows = 4;
        var random = new Random(5);
        var algebra = new Algebra<double, Fp64>(Accelerator, kernel);
        using var network = new Network<double, Fp64>(Accelerator, algebra, Shape(false), 2);
        using var work = network.Prepare(rows, true);
        var width = network.Shape.Inputs + 1;
        var values = Enumerable.Range(0, rows * width).Select(i => i % width == width - 1 ? 1 : random.NextDouble() * 2 - 1).ToArray();
        using var input = Accelerator.Allocate1D(values);
        double Sum() => network.Forward(work, input.View, rows).GetAsArray().Sum();
        Sum();
        work.OutputSlope.CopyFromCPU(Enumerable.Repeat(1.0, rows * 2).ToArray());
        network.Backward(work, rows);
        var found = network.InputSlope(work, rows).GetAsArray();
        const double shift = 1e-5;
        for (var i = 0; i < rows * network.Shape.Inputs; i++)
        {
            var at = i / network.Shape.Inputs * width + i % network.Shape.Inputs;
            var kept = values[at];
            values[at] = kept + shift;
            input.CopyFromCPU(values);
            var high = Sum();
            values[at] = kept - shift;
            input.CopyFromCPU(values);
            var numerical = (high - Sum()) / (2 * shift);
            values[at] = kept;
            Assert.InRange(found[i] - numerical, -1e-6, 1e-6);
        }
    }

    [Fact]
    public void Kernel_and_direct_products_agree()
    {
        const int rows = 700;
        float[] Run(bool kernel)
        {
            var algebra = new Algebra<float, Fp32>(Accelerator, kernel);
            using var network = new Network<float, Fp32>(Accelerator, algebra, new(20, [64, 33], 5), 3);
            using var work = network.Prepare(rows, true);
            using var input = Accelerator.Allocate1D(Enumerable.Range(0, rows * 21).Select(i => i % 21 == 20 ? 1 : MathF.Sin(i)).ToArray());
            network.Forward(work, input.View, rows).CopyTo(work.OutputSlope);
            network.Backward(work, rows);
            return [.. work.Output.GetAsArray(), .. network.Gradients.GetAsArray()];
        }
        var (direct, own) = (Run(false), Run(true));
        for (var i = 0; i < direct.Length; i++)
            Assert.InRange(direct[i] - own[i], -2e-5f * (1 + MathF.Abs(own[i])), 2e-5f * (1 + MathF.Abs(own[i])));
    }

    /// <summary>手本の関数を、例から覚えられること。</summary>
    [Fact]
    public void Learns_a_function_from_examples()
    {
        const int rows = 512;
        var algebra = new Algebra<float, Fp32>(Accelerator);
        using var network = new Network<float, Fp32>(Accelerator, algebra, new(2, [32, 32], 1), 5);
        using var optimizer = new Optimizer<float, Fp32>(Accelerator, algebra, network, new());
        using var work = network.Prepare(rows, true);
        using var rate = Accelerator.Allocate1D(new[] { 0.003f });
        var random = new Random(8);
        var loss = 0f;
        for (var step = 0; step < 1500; step++)
        {
            var points = Enumerable.Range(0, rows).Select(_ => (X: random.NextSingle() * 4 - 2, Y: random.NextSingle() * 4 - 2)).ToArray();
            using var input = Accelerator.Allocate1D(points.SelectMany(p => new[] { p.X, p.Y, 1 }).ToArray());
            var errors = network.Forward(work, input.View, rows).GetAsArray().Zip(points, (y, p) => y - MathF.Sin(2 * p.X) * p.Y).ToArray();
            loss = errors.Average(e => e * e);
            work.OutputSlope.CopyFromCPU(errors.Select(e => e / rows).ToArray());
            network.Backward(work, rows);
            optimizer.Step(rate.View);
        }
        // 何も覚えない時の誤差は、約 0.67。
        Assert.InRange(loss, 0, 0.01f);
    }

    [Fact]
    public void Sums_every_row_of_each_column()
    {
        var algebra = new Algebra<double, Fp64>(Accelerator);
        const int rows = 2500;
        using var values = Accelerator.Allocate1D(Enumerable.Range(0, rows * 3).Select(i => (double)i).ToArray());
        using var work = Accelerator.Allocate1D<double>(Algebra<double, Fp64>.SumSize(rows, 3));
        using var to = Accelerator.Allocate1D<double>(3);
        algebra.Sum(rows, 3, values.View, work.View, to.View);
        Assert.Equal(Enumerable.Range(0, 3).Select(c => Enumerable.Range(0, rows).Sum(r => r * 3.0 + c)), to.GetAsArray1D());
    }

    /// <summary>勾配が数でなくなっても、重みは壊れない。</summary>
    [Fact]
    public void Broken_gradient_is_skipped()
    {
        var algebra = new Algebra<float, Fp32>(Accelerator);
        using var network = new Network<float, Fp32>(Accelerator, algebra, new(2, [4], 1), 5);
        using var optimizer = new Optimizer<float, Fp32>(Accelerator, algebra, network, new());
        using var rate = Accelerator.Allocate1D(new[] { 0.1f });
        var before = network.Weights.GetAsArray();
        network.Gradients.CopyFromCPU(Enumerable.Range(0, before.Length).Select(i => i == 3 ? float.NaN : 1).ToArray());
        optimizer.Step(rate.View);
        Assert.Equal(before, network.Weights.GetAsArray());
    }
}
