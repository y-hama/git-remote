using Env3D.Core.Mathematics;
using Env3D.Simulation.Grids;

namespace Env3D.Simulation.Tests;

/// <summary>共有の格子と粒子の統計量 (設計 08 §2、S08-T01)。既知の分布から作った粒子で確かめる。</summary>
public sealed class GridStatisticsTests
{
    private const double KB = 1.380649e-23, M = 6.6335209e-26;   // アルゴン原子

    private static double Gauss(Random r) => Math.Sqrt(-2 * Math.Log(1 - r.NextDouble())) * Math.Cos(2 * Math.PI * r.NextDouble());

    /// <summary>温度 t・流れ flow のマクスウェル分布の気体を、辺 l の箱に一様に置く。</summary>
    private static (Vec3d[] X, Vec3d[] V, double[] M) Gas(int n, double t, Vec3d flow, double l = 1, int seed = 1)
    {
        var r = new Random(seed);
        double s = Math.Sqrt(KB * t / M);
        var x = new Vec3d[n]; var v = new Vec3d[n]; var m = new double[n];
        for (int i = 0; i < n; i++)
        {
            x[i] = new Vec3d(r.NextDouble(), r.NextDouble(), r.NextDouble()) * l;
            v[i] = flow + s * new Vec3d(Gauss(r), Gauss(r), Gauss(r));
            m[i] = M;
        }
        return (x, v, m);
    }

    [Fact]
    public void Deposit_ConservesTotal_AndSampleIsLinear()
    {
        var g = new GridField(Vec3d.Zero, 0.1, 10, 10, 10);
        var r = new Random(2);
        double total = 0;
        for (int i = 0; i < 1000; i++)
        {
            var p = new Vec3d(0.1 + 0.8 * r.NextDouble(), 0.1 + 0.8 * r.NextDouble(), 0.1 + 0.8 * r.NextDouble());
            double q = r.NextDouble(); total += q;
            g.Deposit("q", p, q);
        }
        Assert.Equal(total, g.Sum("q"), 1e-10);
        // 線形な場 f = 2x − y + 3z はセルの中心の値から三重線形補間で正確に戻る
        var f = g.Channel("f");
        for (int k = 0; k < 10; k++) for (int j = 0; j < 10; j++) for (int i = 0; i < 10; i++)
        {
            var c = g.CellCenter(i, j, k);
            f[g.Index(i, j, k)] = 2 * c.X - c.Y + 3 * c.Z;
        }
        var pt = new Vec3d(0.33, 0.47, 0.71);
        Assert.Equal(2 * pt.X - pt.Y + 3 * pt.Z, g.Sample("f", pt), 1e-12);
    }

    [Fact]
    public void Fit_EnclosesPoints_WithCubicCells()
    {
        var pts = new[] { new Vec3d(-1, 0, 0), new Vec3d(3, 1, 0.5) };
        var g = GridField.Fit(pts, 32);
        Assert.Equal(4.0 / 32, g.H, 12);
        foreach (var p in pts) Assert.True(g.TryCell(p, out _, out _, out _));
        Assert.True(g.Nx <= 34 && g.Ny >= 3 && g.Nz >= 3);
    }

    /// <summary>全体と各セルの温度が与えた温度 (流れを差し引く)、圧力が n k T、流れの速度が与えた値。</summary>
    [Fact]
    public void Temperature_Pressure_Flow_FromKnownGas()
    {
        double t = 300; var flow = new Vec3d(200, -50, 10);
        var (x, v, m) = Gas(200000, t, flow);
        var s = ParticleStatistics.Compute(x, v, m, KB, resolution: 4);
        Assert.Equal(t, s.GlobalTemperature, t * 0.01);
        Assert.True((s.GlobalFlow - flow).Length < 2, $"流れ {s.GlobalFlow}");
        var g = s.Grid;
        double[] cnt = g.Channel(ParticleStatistics.Count), tc = g.Channel(ParticleStatistics.Temperature), p = g.Channel(ParticleStatistics.Pressure),
            nd = g.Channel(ParticleStatistics.NumberDensity), ux = g.Channel(ParticleStatistics.FlowX);
        int used = 0; double mean = 0;
        for (int c = 0; c < g.CellCount; c++)
        {
            if (cnt[c] < 2000) continue;   // 端の (箱の外にかかる) セルは粒子が少ない
            used++;
            // 1 セル約 2,400 個: 温度の統計誤差 √(2/(3N)) ≈ 1.7%。各セルは 4σ、平均は 1%
            Assert.Equal(t, tc[c], t * 0.07);
            mean += tc[c];
            Assert.Equal(nd[c] * KB * tc[c], p[c], p[c] * 1e-12);
            Assert.Equal(flow.X, ux[c], 20.0);
        }
        Assert.True(used >= 8);
        Assert.Equal(t, mean / used, t * 0.01);
        Assert.Equal(x.Length, g.Sum(ParticleStatistics.Count), 1e-6);
    }

    /// <summary>速さの分布がマクスウェル・ボルツマン分布に従う (カイ二乗検定。自由度 29 で有意水準 1% の棄却限界 49.6)。</summary>
    [Fact]
    public void SpeedHistogram_MatchesMaxwellBoltzmann()
    {
        double t = 500;
        var (_, v, _) = Gas(100000, t, Vec3d.Zero, seed: 3);
        double vMax = 4 * Math.Sqrt(2 * KB * t / M);
        int bins = 30;
        var h = ParticleStatistics.SpeedHistogram(v, bins, vMax);
        double chi = 0;
        for (int b = 0; b < bins; b++)
        {
            double e = v.Length * (ParticleStatistics.MaxwellBoltzmannCdf((b + 1) * vMax / bins, M, t, KB) - ParticleStatistics.MaxwellBoltzmannCdf(b * vMax / bins, M, t, KB));
            if (e < 5) continue;
            chi += (h[b] - e) * (h[b] - e) / e;
        }
        Assert.True(chi < 49.6, $"χ² = {chi:F1}");
        // 密度は累積の微分
        double v0 = 400, dv = 1e-3;
        Assert.Equal((ParticleStatistics.MaxwellBoltzmannCdf(v0 + dv, M, t, KB) - ParticleStatistics.MaxwellBoltzmannCdf(v0 - dv, M, t, KB)) / (2 * dv),
            ParticleStatistics.MaxwellBoltzmann(v0, M, t, KB), 1e-9);
    }

    /// <summary>マクスウェル・ユットナー分布は確率として 1 に規格化され、低温ではマクスウェル・ボルツマン分布に近づく。</summary>
    [Theory]
    [InlineData(0.01)]
    [InlineData(1.0)]
    public void MaxwellJuttner_NormalizedAndLimit(double theta)
    {
        double c = 299792458, m = 9.1093837015e-31, t = theta * m * c * c / KB;
        double s = 0; int n = 200000;
        double k2 = ParticleStatistics.BesselK2Scaled(1 / theta);
        for (int i = 0; i < n; i++) { double v = (i + 0.5) / n * c; s += ParticleStatistics.MaxwellJuttner(v, m, t, KB, c, k2); }
        Assert.Equal(1, s * c / n, 2e-3);
        if (theta < 0.1)
        {
            double v = Math.Sqrt(2 * KB * t / m);
            Assert.Equal(ParticleStatistics.MaxwellBoltzmann(v, m, t, KB), ParticleStatistics.MaxwellJuttner(v, m, t, KB, c), ParticleStatistics.MaxwellBoltzmann(v, m, t, KB) * 0.05);
        }
    }

    [Fact]
    public void Erf_KnownValues()
    {
        Assert.Equal(0.8427007929497149, ParticleStatistics.Erf(1), 1e-14);
        Assert.Equal(0.9999779095030014, ParticleStatistics.Erf(3), 1e-14);
        Assert.Equal(-0.5204998778130465, ParticleStatistics.Erf(-0.5), 1e-14);
        Assert.Equal(0.9953222650189527, ParticleStatistics.Erf(2), 1e-14);
    }

    /// <summary>相対論的な運動エネルギーは低速で ½ m v² に一致し、γ − 1 が正しい。</summary>
    [Fact]
    public void RelativisticKinetic()
    {
        double c = 299792458;
        Assert.Equal(0.5 * 2 * 1e6, ParticleStatistics.KineticEnergy(2, new Vec3d(1000, 0, 0), c, out _), 1e-4);   // 相対論の補正 (3/8) m v⁴/c² ≈ 8e-6
        double v = 0.6 * c;
        Assert.Equal(0.25 * c * c, ParticleStatistics.KineticEnergy(1, new Vec3d(0, v, 0), c, out double gm1), c * c * 1e-14);
        Assert.Equal(0.25, gm1, 14);
    }
}
