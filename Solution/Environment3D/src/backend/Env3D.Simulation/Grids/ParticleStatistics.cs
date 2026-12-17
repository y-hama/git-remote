using Env3D.Core.Mathematics;

namespace Env3D.Simulation.Grids;

/// <summary>
/// 粒子系の統計量 (設計 08 §2、S08-T01)。粒子の質量・速度を格子に CIC で配分し、セルごとに
/// 数密度・質量密度・流れの速度 u (重心速度)・温度・エネルギー密度・圧力を求める。全体の値と速度分布も。
/// 温度: 流れを差し引いた運動エネルギーから (3/2) N k T = Σ ½ m |v − u|²。相対論的な粒子では運動エネルギーに (γ − 1) m c² を使う
/// (流れの差し引きは非相対論の式。近似として明示する)。
/// 圧力: ビリアル p = (N k T + ⅓ Σ W_i) / V (W_i は粒子 i の粒子間力のビリアル ½ Σ_j r_ij·F_ij。なければ理想気体)。
/// </summary>
public sealed class ParticleStatistics
{
    public const string Count = "stat.count", Mass = "stat.mass", MomX = "stat.px", MomY = "stat.py", MomZ = "stat.pz", Kinetic = "stat.ke",
        Virial = "stat.virial", NumberDensity = "stat.n", Density = "stat.rho", FlowX = "stat.ux", FlowY = "stat.uy", FlowZ = "stat.uz",
        Temperature = "stat.T", EnergyDensity = "stat.e", Pressure = "stat.p";

    /// <summary>セルの粒子数 (CIC の重みの和) がこれ未満なら統計誤差が大きい (表示で薄くする)。</summary>
    public const double MinCount = 10;

    public GridField Grid { get; }
    /// <summary>全体の温度 (K)、粒子数、全体の重心速度、全運動エネルギー (流れを含む)。</summary>
    public double GlobalTemperature { get; private set; }
    public int ParticleCount { get; private set; }
    public Vec3d GlobalFlow { get; private set; }
    public double TotalKinetic { get; private set; }
    /// <summary>γ − 1 > 0.01 の粒子の割合 (相対論的な温度の定義の近似を示すため)。</summary>
    public double RelativisticFraction { get; private set; }

    private ParticleStatistics(GridField g) { Grid = g; }

    /// <summary>
    /// x: 位置、v: 速度 (m/s)、m: 質量 (kg)。virial は省略可。c は光速 (相対論的な運動エネルギーに使う。∞ なら非相対論)。
    /// grid を省略すると粒子を囲む 64³ 以下の格子を作る。
    /// </summary>
    public static ParticleStatistics Compute(IReadOnlyList<Vec3d> x, IReadOnlyList<Vec3d> v, IReadOnlyList<double> m, double kB,
        double c = double.PositiveInfinity, IReadOnlyList<double>? virial = null, GridField? grid = null, int resolution = 64)
    {
        int n = x.Count;
        if (v.Count != n || m.Count != n || (virial is not null && virial.Count != n)) throw new ArgumentException("粒子の配列の長さが合いません");
        var g = grid ?? GridField.Fit(x, resolution);
        var s = new ParticleStatistics(g) { ParticleCount = n };
        double[] cnt = g.Channel(Count), mass = g.Channel(Mass), px = g.Channel(MomX), py = g.Channel(MomY), pz = g.Channel(MomZ), ke = g.Channel(Kinetic), vir = g.Channel(Virial);
        double mt = 0, ket = 0, rel = 0; var pt = Vec3d.Zero;
        // 運動エネルギー: 非相対論 ½ m v²、相対論 (γ − 1) m c²。差し引く流れの分は ½ m u² (近似)
        for (int i = 0; i < n; i++)
        {
            var vi = v[i]; double mi = m[i];
            double k = KineticEnergy(mi, vi, c, out double gm1);
            if (gm1 > 0.01) rel++;
            mt += mi; pt += mi * vi; ket += k;
            double w = virial?[i] ?? 0;
            g.Weights(x[i], (cell, wt) =>
            {
                cnt[cell] += wt; mass[cell] += wt * mi;
                px[cell] += wt * mi * vi.X; py[cell] += wt * mi * vi.Y; pz[cell] += wt * mi * vi.Z;
                ke[cell] += wt * k; vir[cell] += wt * w;
            });
        }
        s.TotalKinetic = ket;
        s.RelativisticFraction = n > 0 ? rel / n : 0;
        s.GlobalFlow = mt > 0 ? pt / mt : Vec3d.Zero;
        double thermal = ket - 0.5 * (mt > 0 ? pt.LengthSquared / mt : 0);
        s.GlobalTemperature = n > 0 ? 2 * Math.Max(0, thermal) / (3 * n * kB) : 0;
        double vol = g.CellVolume;
        double[] nd = g.Channel(NumberDensity), rho = g.Channel(Density), ux = g.Channel(FlowX), uy = g.Channel(FlowY), uz = g.Channel(FlowZ),
            t = g.Channel(Temperature), e = g.Channel(EnergyDensity), p = g.Channel(Pressure);
        for (int cell = 0; cell < g.CellCount; cell++)
        {
            nd[cell] = cnt[cell] / vol;
            rho[cell] = mass[cell] / vol;
            e[cell] = ke[cell] / vol;
            if (mass[cell] <= 0) continue;
            var pc = new Vec3d(px[cell], py[cell], pz[cell]);
            ux[cell] = pc.X / mass[cell]; uy[cell] = pc.Y / mass[cell]; uz[cell] = pc.Z / mass[cell];
            double th = Math.Max(0, ke[cell] - 0.5 * pc.LengthSquared / mass[cell]);
            t[cell] = cnt[cell] > 0 ? 2 * th / (3 * cnt[cell] * kB) : 0;
            p[cell] = (2.0 / 3 * th + vir[cell] / 3) / vol;
        }
        return s;
    }

    /// <summary>運動エネルギー (c = ∞ なら ½ m v²、それ以外は (γ − 1) m c²)。gm1 = γ − 1。</summary>
    public static double KineticEnergy(double m, Vec3d v, double c, out double gm1)
    {
        double v2 = v.LengthSquared;
        if (double.IsInfinity(c)) { gm1 = 0; return 0.5 * m * v2; }
        double b2 = v2 / (c * c);
        if (b2 >= 1) throw new ArgumentException("光速以上の速度です");
        gm1 = b2 / (Math.Sqrt(1 - b2) * (1 + Math.Sqrt(1 - b2)));   // γ − 1 = β²/(s(1 + s))、s = 1/γ (桁落ちしない形)
        return gm1 * m * c * c;
    }

    /// <summary>速さのヒストグラム (0 〜 vMax を bins 個に。範囲外は数えない)。</summary>
    public static int[] SpeedHistogram(IEnumerable<Vec3d> v, int bins, double vMax)
    {
        var h = new int[bins];
        foreach (var vi in v)
        {
            int b = (int)(vi.Length / vMax * bins);
            if (b >= 0 && b < bins) h[b]++;
        }
        return h;
    }

    /// <summary>マクスウェル・ボルツマン分布の速さの確率密度 f(v) = 4π v² (m/(2πkT))^{3/2} exp(−m v²/(2kT))。</summary>
    public static double MaxwellBoltzmann(double v, double m, double t, double kB)
    {
        double a = m / (2 * kB * t);
        return 4 * Math.PI * v * v * Math.Pow(a / Math.PI, 1.5) * Math.Exp(-a * v * v);
    }

    /// <summary>マクスウェル・ボルツマン分布の累積 F(v) = erf(x) − (2/√π) x e^{−x²}、x = v √(m/(2kT))。</summary>
    public static double MaxwellBoltzmannCdf(double v, double m, double t, double kB)
    {
        double x = v * Math.Sqrt(m / (2 * kB * t));
        return Erf(x) - 2 / Math.Sqrt(Math.PI) * x * Math.Exp(-x * x);
    }

    /// <summary>
    /// マクスウェル・ユットナー分布の速さの確率密度 f(v) = γ⁵ β² / (c θ K₂(1/θ)) exp(−γ/θ)、θ = kT/(mc²)。
    /// K₂ は第 2 種変形ベッセル関数 (数値積分で求める)。
    /// </summary>
    public static double MaxwellJuttner(double v, double m, double t, double kB, double c) =>
        MaxwellJuttner(v, m, t, kB, c, BesselK2Scaled(m * c * c / (kB * t)));

    /// <summary>K₂(1/θ) e^{1/θ} (BesselK2Scaled) を先に求めておく版 (多くの v で使うとき)。</summary>
    public static double MaxwellJuttner(double v, double m, double t, double kB, double c, double k2Scaled)
    {
        double th = kB * t / (m * c * c), b = v / c;
        if (b >= 1) return 0;
        double g = 1 / Math.Sqrt(1 - b * b);
        // exp(−1/θ) を外に出して K₂(1/θ) e^{1/θ} を求める (θ が小さくても桁あふれしない)
        double k2s = k2Scaled;
        return g * g * g * g * g * b * b / (c * th * k2s) * Math.Exp(-(g - 1) / th);
    }

    /// <summary>K₂(z) e^z = ∫₀^∞ cosh(2t) e^{−z (cosh t − 1)} dt (台形則。被積分関数は滑らかで急に減るので精度は高い)。</summary>
    public static double BesselK2Scaled(double z)
    {
        double tMax = Math.Acosh(1 + 60 / z) + 1, h = tMax / 4000, s = 0;
        for (int i = 0; i <= 4000; i++)
        {
            double t = i * h, f = Math.Cosh(2 * t) * Math.Exp(-z * (Math.Cosh(t) - 1));
            s += (i == 0 || i == 4000 ? 0.5 : 1) * f;
        }
        return s * h;
    }

    /// <summary>誤差関数 (Abramowitz–Stegun 7.1.26 より精度の高い、級数と連分数の組み合わせ。相対誤差 1e-14 程度)。</summary>
    public static double Erf(double x)
    {
        if (x < 0) return -Erf(-x);
        if (x < 2.5)
        {
            double sum = x, term = x, x2 = x * x;
            for (int n = 1; n < 200; n++)
            {
                term *= -x2 / n;
                double add = term / (2 * n + 1);
                sum += add;
                if (Math.Abs(add) < 1e-17 * Math.Abs(sum)) break;
            }
            return 2 / Math.Sqrt(Math.PI) * sum;
        }
        // erfc の連分数 (Lentz 法)
        double tiny = 1e-300, f = x, cc = x, d = 0;
        for (int n = 1; n < 300; n++)
        {
            double an = n * 0.5;
            d = x + an * d; if (Math.Abs(d) < tiny) d = tiny; d = 1 / d;
            cc = x + an / cc; if (Math.Abs(cc) < tiny) cc = tiny;
            double del = cc * d; f *= del;
            if (Math.Abs(del - 1) < 1e-16) break;
        }
        return 1 - Math.Exp(-x * x) / Math.Sqrt(Math.PI) / f;
    }
}
