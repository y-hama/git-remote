using Env3D.Simulation.Modules;
using Env3D.Simulation.Grids;
using Xunit;

namespace Env3D.Validation.Tests.Statistical;

/// <summary>速さの分布 (S08-T06 の表示): マクスウェル分布から引いた速さの度数は理論の曲線に近く、曲線の面積は 1 に近い。</summary>
public class SpeedHistogramTests
{
    [Fact]
    public void MaxwellSample_MatchesTheory()
    {
        const int n = 200000;
        const double sigma = 2.0;   // 各成分の標準偏差 (√(kT/m))
        var speeds = new double[n];
        for (int i = 0; i < n; i++)
        {
            double x = sigma * CounterRandom.Gaussian(7UL, (ulong)i, 0UL, 0UL), y = sigma * CounterRandom.Gaussian(7UL, (ulong)i, 1UL, 0UL), z = sigma * CounterRandom.Gaussian(7UL, (ulong)i, 2UL, 0UL);
            speeds[i] = Math.Sqrt(x * x + y * y + z * z);
        }
        var h = SpeedHistogram.Compute(speeds)!;
        Assert.Equal(3 * sigma * sigma, h.MeanSquare, 0.05);
        double area = h.Theory.Sum() * h.BinWidth, measured = h.Measured.Sum() * h.BinWidth;
        Assert.Equal(1, area, 0.01);
        Assert.Equal(1, measured, 0.01);
        double peak = h.Theory.Max();
        for (int k = 0; k < h.Measured.Length; k++) Assert.True(Math.Abs(h.Measured[k] - h.Theory[k]) < 0.05 * peak, $"区間 {k}");
    }

    [Fact]
    public void TooFewParticles_GiveNull() => Assert.Null(SpeedHistogram.Compute([1.0, 2.0]));
}
