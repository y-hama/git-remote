namespace Env3D.Simulation.Grids;

/// <summary>
/// 粒子の速さの分布 (S08-T06 の表示)。度数を確率密度 (1/(m/s)) にし、同じ ⟨v²⟩ のマクスウェル・ボルツマン分布
/// f(v) = 4π (a/π)^{3/2} v² e^{−a v²}、a = 3 / (2⟨v²⟩) (= m / 2kT) を並べる。1 種類の粒子・流れのない気体を想定する。
/// </summary>
public sealed record SpeedHistogram(double BinWidth, double[] Measured, double[] Theory, double MeanSquare, int Count)
{
    public const int DefaultBins = 32;

    public static SpeedHistogram? Compute(IReadOnlyList<double> speeds, int bins = DefaultBins)
    {
        int n = speeds.Count;
        if (n < ParticleStatistics.MinCount) return null;
        double sq = 0;
        foreach (var v in speeds) sq += v * v;
        double ms = sq / n;
        if (!(ms > 0) || !double.IsFinite(ms)) return null;
        // 範囲は根二乗平均の 3 倍 (分布の 99.99% 以上を含む)
        double width = 3 * Math.Sqrt(ms) / bins;
        var measured = new double[bins];
        foreach (var v in speeds)
        {
            int k = (int)(v / width);
            if (k >= 0 && k < bins) measured[k]++;
        }
        for (int k = 0; k < bins; k++) measured[k] /= n * width;
        double a = 3 / (2 * ms);
        var theory = new double[bins];
        for (int k = 0; k < bins; k++)
        {
            double v = (k + 0.5) * width;
            theory[k] = 4 * Math.PI * Math.Pow(a / Math.PI, 1.5) * v * v * Math.Exp(-a * v * v);
        }
        return new SpeedHistogram(width, measured, theory, ms, n);
    }
}
