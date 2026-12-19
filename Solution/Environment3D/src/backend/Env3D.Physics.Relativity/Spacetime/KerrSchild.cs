using Env3D.Core.Mathematics;

namespace Env3D.Physics.Relativity.Spacetime;

/// <summary>
/// カー時空 (質量 M、スピン a、スピンは +z 向き) のデカルト型のカー・シルト座標 (t, x, y, z) (設計 10 §2.1)。G = c = 1。
/// g_μν = η_μν + 2 H l_μ l_ν、η = diag(−1, 1, 1, 1)、H = M r³ / (r⁴ + a² z²)、
/// l_μ = (1, (r x + a y)/(r² + a²), (r y − a x)/(r² + a²), z / r)。r は r⁴ − (x² + y² + z² − a²) r² − a² z² = 0 の正の根 (ボイヤー・リンキストの r と同じ)。
/// l は η についても g についても光的なので、逆の計量は g^μν = η^μν − 2 H l^μ l^ν (l^μ = η^μν l_ν) と閉じた形になる。
/// 計量は時刻に依らない (定常) ので ∂_t g = 0。空間の偏微分は Dual3 (前進型の自動微分) で解析式から正確に求める
/// (設計の「記号微分した式を生成する」の代わり。値は丸めの誤差の範囲で同じで、生成のしくみが要らない)。
/// a = 0 でシュワルツシルト時空 (H = M / r、l = (1, x/r, y/r, z/r))。地平線の上と内側でも正則 (r = 0 の環の特異点を除く)。
/// </summary>
public sealed class KerrSchild
{
    public double M { get; }
    public double A { get; }

    public KerrSchild(double mass, double spin = 0)
    {
        if (!(mass > 0)) throw new ArgumentOutOfRangeException(nameof(mass), "質量は正");
        if (!(Math.Abs(spin) < mass)) throw new ArgumentOutOfRangeException(nameof(spin), "|a| < M (極限のカーと裸の特異点は扱わない)");
        M = mass; A = spin;
    }

    /// <summary>外側の地平線の半径 r₊ = M + √(M² − a²)。</summary>
    public double HorizonRadius => M + Math.Sqrt(M * M - A * A);

    /// <summary>点 x のカー・シルトの r (ボイヤー・リンキストの r)。</summary>
    public double R(Vec3d x)
    {
        double a2 = A * A, b = x.LengthSquared - a2;
        return Math.Sqrt(0.5 * b + Math.Sqrt(0.25 * b * b + a2 * x.Z * x.Z));
    }

    /// <summary>H と l_μ (μ = 0..3) を自動微分の数で求める。</summary>
    public void Fields(Vec3d p, out Dual3 h, Span<Dual3> l)
    {
        Dual3 x = new(p.X, 1, 0, 0), y = new(p.Y, 0, 1, 0), z = new(p.Z, 0, 0, 1);
        double a = A, a2 = a * a;
        var b = x * x + y * y + z * z - a2;
        var r2 = 0.5 * b + Dual3.Sqrt(0.25 * (b * b) + a2 * (z * z));
        var r = Dual3.Sqrt(r2);
        var den = r2 + a2;
        h = M * (r2 * r) / (r2 * r2 + a2 * (z * z));
        l[0] = 1;
        l[1] = (r * x + a * y) / den;
        l[2] = (r * y - a * x) / den;
        l[3] = z / r;
    }

    /// <summary>計量 g_μν (16 個、行優先) と、その空間の偏微分 dg[k][μν] = ∂_k g_μν (k = 0: x, 1: y, 2: z。48 個、k が外側)。</summary>
    public void Metric(Vec3d p, Span<double> g, Span<double> dg)
    {
        Span<Dual3> l = stackalloc Dual3[4];
        Fields(p, out var h, l);
        for (int m = 0; m < 4; m++)
            for (int n = m; n < 4; n++)
            {
                var v = 2 * (h * l[m] * l[n]);
                double eta = m != n ? 0 : m == 0 ? -1 : 1;
                g[4 * m + n] = g[4 * n + m] = eta + v.V;
                if (dg.Length >= 48)
                    for (int k = 0; k < 3; k++) dg[16 * k + 4 * m + n] = dg[16 * k + 4 * n + m] = v.D(k);
            }
    }

    /// <summary>計量 g_μν だけ。</summary>
    public void Metric(Vec3d p, Span<double> g) => Metric(p, g, []);

    /// <summary>逆の計量 g^μν = η^μν − 2 H l^μ l^ν。</summary>
    public void InverseMetric(Vec3d p, Span<double> gi)
    {
        Span<Dual3> l = stackalloc Dual3[4];
        Fields(p, out var h, l);
        Span<double> lu = [-l[0].V, l[1].V, l[2].V, l[3].V];
        for (int m = 0; m < 4; m++)
            for (int n = 0; n < 4; n++)
            {
                double eta = m != n ? 0 : m == 0 ? -1 : 1;
                gi[4 * m + n] = eta - 2 * h.V * lu[m] * lu[n];
            }
    }

    /// <summary>クリストッフェル記号 Γ^μ_αβ (64 個、index = 16 μ + 4 α + β) = ½ g^μν (∂_α g_νβ + ∂_β g_να − ∂_ν g_αβ)。</summary>
    public void Christoffel(Vec3d p, Span<double> gamma)
    {
        Span<double> g = stackalloc double[16], dg = stackalloc double[48], gi = stackalloc double[16], low = stackalloc double[64];
        Metric(p, g, dg);
        InverseMetric(p, gi);
        // ∂_μ g (μ = 0 は時刻で 0)
        static double D(ReadOnlySpan<double> dg, int mu, int a, int b) => mu == 0 ? 0 : dg[16 * (mu - 1) + 4 * a + b];
        for (int n = 0; n < 4; n++)
            for (int a = 0; a < 4; a++)
                for (int b = a; b < 4; b++)
                    low[16 * n + 4 * a + b] = low[16 * n + 4 * b + a] = 0.5 * (D(dg, a, n, b) + D(dg, b, n, a) - D(dg, n, a, b));
        for (int m = 0; m < 4; m++)
            for (int a = 0; a < 4; a++)
                for (int b = a; b < 4; b++)
                {
                    double s = 0;
                    for (int n = 0; n < 4; n++) s += gi[4 * m + n] * low[16 * n + 4 * a + b];
                    gamma[16 * m + 4 * a + b] = gamma[16 * m + 4 * b + a] = s;
                }
    }

    /// <summary>
    /// 測地線の加速度 du^μ/dτ = −Γ^μ_αβ u^α u^β。Γ を組み立てずに Γ_ναβ u^α u^β = u^α u^β ∂_α g_νβ − ½ u^α u^β ∂_ν g_αβ を先に縮約する。
    /// </summary>
    public void GeodesicAcceleration(Vec3d p, ReadOnlySpan<double> u, Span<double> acc)
    {
        Span<double> g = stackalloc double[16], dg = stackalloc double[48], gi = stackalloc double[16];
        Metric(p, g, dg);
        InverseMetric(p, gi);
        // q_k = u^α u^β ∂_k g_αβ (k 空間)
        Span<double> q = stackalloc double[3], low = stackalloc double[4];
        for (int k = 0; k < 3; k++)
        {
            double s = 0;
            for (int a = 0; a < 4; a++) for (int b = 0; b < 4; b++) s += u[a] * u[b] * dg[16 * k + 4 * a + b];
            q[k] = s;
        }
        for (int n = 0; n < 4; n++)
        {
            double s = 0;
            for (int k = 0; k < 3; k++)
            {
                double w = 0;
                for (int b = 0; b < 4; b++) w += u[b] * dg[16 * k + 4 * n + b];
                s += u[k + 1] * w;
            }
            if (n > 0) s -= 0.5 * q[n - 1];
            low[n] = s;
        }
        for (int m = 0; m < 4; m++)
        {
            double s = 0;
            for (int n = 0; n < 4; n++) s += gi[4 * m + n] * low[n];
            acc[m] = -s;
        }
    }

    /// <summary>g_μν u^μ u^ν。</summary>
    public double Norm(Vec3d p, ReadOnlySpan<double> u)
    {
        Span<double> g = stackalloc double[16];
        Metric(p, g);
        double s = 0;
        for (int m = 0; m < 4; m++) for (int n = 0; n < 4; n++) s += g[4 * m + n] * u[m] * u[n];
        return s;
    }

    /// <summary>u_μ = g_μν u^ν。</summary>
    public void Lower(Vec3d p, ReadOnlySpan<double> u, Span<double> low)
    {
        Span<double> g = stackalloc double[16];
        Metric(p, g);
        for (int m = 0; m < 4; m++) { double s = 0; for (int n = 0; n < 4; n++) s += g[4 * m + n] * u[n]; low[m] = s; }
    }
}
