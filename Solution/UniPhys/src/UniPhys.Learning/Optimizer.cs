using UniPhys.Compute;
using System.Numerics;
using ILGPU;
using ILGPU.Runtime;
using UniPhys.Physics;

namespace UniPhys.Learning;

/// <summary>重みの直し方の決まり。</summary>
/// <param name="MostNorm">勾配全体の長さの上限。超えたら、向きを保って縮める。</param>
public sealed record OptimizerSettings(double First = 0.9, double Second = 0.999, double Small = 1e-8, double MostNorm = 1);

/// <summary>重みを1回直す時の係数。</summary>
public struct OptimizerRates<T> where T : unmanaged
{
    public T First, Second, FirstLeft, SecondLeft, Small, MostNorm;
}

/// <summary>勾配に従って、重みを少しずつ直す（Adam）。</summary>
public sealed class Optimizer<T, TReal> : IDisposable where T : unmanaged, INumber<T> where TReal : struct, IReal<T>
{
    private readonly Network<T, TReal> network;
    private readonly Algebra<T, TReal> algebra;
    private readonly OptimizerSettings settings;
    private readonly MemoryBuffer1D<T, Stride1D.Dense> squares, work, norm, mean, spread;
    private readonly Action<Index1D, ArrayView<T>, ArrayView<T>> square;
    private readonly Action<Index1D, OptimizerRates<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>> step;

    public Optimizer(Accelerator accelerator, Algebra<T, TReal> algebra, Network<T, TReal> network, OptimizerSettings settings)
    {
        (this.network, this.algebra, this.settings) = (network, algebra, settings);
        var count = network.Weights.IntLength;
        (squares, mean, spread) = (accelerator.AllocateZeroed<T>(count), accelerator.AllocateZeroed<T>(count), accelerator.AllocateZeroed<T>(count));
        (work, norm) = (accelerator.AllocateZeroed<T>(Algebra<T, TReal>.SumSize(count, 1)), accelerator.AllocateZeroed<T>(1));
        mean.MemSetToZero();
        spread.MemSetToZero();
        square = algebra.Launcher.Load<ArrayView<T>, ArrayView<T>>(SquareKernel);
        step = algebra.Launcher.Load<OptimizerRates<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>, ArrayView<T>>(StepKernel);
    }

    /// <summary>今までに直した回数。</summary>
    public int Steps { get; set; }
    /// <summary>過去の勾配の平均と、その2乗の平均。保存して続ける時に使う。</summary>
    public ArrayView<T> Mean => mean.View;
    public ArrayView<T> Spread => spread.View;

    public void Dispose()
    {
        foreach (var buffer in new[] { squares, work, norm, mean, spread })
            buffer.Dispose();
    }

    /// <param name="rate">1回に直す大きさ（学習率）。デバイスのメモリに1つ。</param>
    public void Step(ArrayView<T> rate)
    {
        Steps++;
        var count = network.Weights.IntLength;
        square(count, network.Gradients, squares.View);
        algebra.Sum(count, 1, squares.View, work.View, norm.View);
        var rates = new OptimizerRates<T>
        {
            First = TReal.From(settings.First), Second = TReal.From(settings.Second), Small = TReal.From(settings.Small), MostNorm = TReal.From(settings.MostNorm),
            FirstLeft = TReal.From(1 / (1 - Math.Pow(settings.First, Steps))), SecondLeft = TReal.From(1 / (1 - Math.Pow(settings.Second, Steps))),
        };
        step(count, rates, rate, norm.View, network.Gradients, mean.View, spread.View, network.Weights);
    }

    private static void SquareKernel(Index1D i, ArrayView<T> from, ArrayView<T> to) => to[i] = from[i] * from[i];

    private static void StepKernel(Index1D i, OptimizerRates<T> r, ArrayView<T> rate, ArrayView<T> norm, ArrayView<T> gradients, ArrayView<T> mean, ArrayView<T> spread, ArrayView<T> weights)
    {
        // 勾配が数でなくなった時は、重みを壊さないように、その回を飛ばす。
        if (!(norm[0] - norm[0] == T.Zero))
            return;
        var length = TReal.Sqrt(norm[0]);
        var gradient = length > r.MostNorm ? gradients[i] * (r.MostNorm / length) : gradients[i];
        var m = r.First * mean[i] + (T.One - r.First) * gradient;
        var v = r.Second * spread[i] + (T.One - r.Second) * gradient * gradient;
        (mean[i], spread[i]) = (m, v);
        weights[i] -= rate[0] * m * r.FirstLeft / (TReal.Sqrt(v * r.SecondLeft) + r.Small);
    }
}
