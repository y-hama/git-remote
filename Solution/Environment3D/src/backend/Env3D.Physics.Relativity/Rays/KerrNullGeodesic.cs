using Env3D.Physics.Relativity.Elliptic;

namespace Env3D.Physics.Relativity.Rays;

/// <summary>
/// カー時空 (M = 1、ボイヤー・リンキスト座標) の光の測地線の解析解 (設計 10 §3.1)。保存量 λ = L/E、η = Q/E² と、
/// 始点 (r0, θ0) と r・θ の向き (ν_r, ν_θ) から、ミノ時間 τ (dτ = dλ_affine / Σ、E = 1) の関数として位置を返す。
/// <list type="bullet">
/// <item>r(τ): 4 次式 R(r) = (r² + a² − aλ)² − Δ (η + (λ − a)²) の積分の逆を、ワイエルシュトラスの公式 (Whittaker &amp; Watson §20.6) で
/// 根の場合分けなしに書く。始点の (r0, ν_r √R(r0)) から τ が負 (過去) にも正にも使える。</item>
/// <item>θ(τ): u = cos²θ の 2 次式の根 u± から、η &gt; 0 は cos θ = √u+ sn(…)、η &lt; 0 (極の近くに留まる光線) は ±√u+ dn(…)。</item>
/// <item>φ・t: ミノ時間の被積分関数 (r の部分と θ の部分に分かれる) をガウス・ルジャンドルで積む (r(τ)・θ(τ) は τ の解析関数なので収束が速い)。</item>
/// </list>
/// Gralla &amp; Lupsasca (2020) と同じ量 (λ, η, u±, 4 次式 R) を使うが、r(τ) は根の分類の代わりにワイエルシュトラスの形にした (作りが簡単で、同じ式がどの場合にも使える)。
/// </summary>
public sealed class KerrNullGeodesic
{
    public double A { get; }
    public double Lambda { get; }
    public double Eta { get; }
    public double R0 { get; }
    public double CosTheta0 { get; }
    // 4 次式 R(r) = r⁴ + c2 r² + c1 r + c0
    private readonly double _c2, _c1, _c0;
    private readonly Weierstrass _wp;
    private readonly double _sqrtR0, _dR0, _d2R0, _d3R0, _d4R0;
    // θ
    private readonly int _thetaKind;   // 0: 赤道に留まる、1: η > 0 (sn)、2: η < 0 (dn)
    private readonly double _uPlus, _thetaRate, _thetaM, _thetaW0, _thetaSign;

    /// <param name="nuR">始点の dr/dτ の符号 (+1 外向き、−1 内向き)。</param>
    /// <param name="nuTheta">始点の dθ/dτ の符号 (+1 は θ が増える = 南へ)。</param>
    public KerrNullGeodesic(double a, double lambda, double eta, double r0, double theta0, int nuR, int nuTheta)
    {
        A = a; Lambda = lambda; Eta = eta; R0 = r0; CosTheta0 = Math.Cos(theta0);
        _c2 = a * a - eta - lambda * lambda;
        _c1 = 2 * (eta + (lambda - a) * (lambda - a));
        _c0 = -a * a * eta;
        // ワイエルシュトラスの不変量 (f = r⁴ + 6 a2 r² + 4 a3 r + a4)
        double a2 = _c2 / 6, a3 = _c1 / 4, a4 = _c0;
        _wp = new Weierstrass(a4 + 3 * a2 * a2, a2 * a4 - a2 * a2 * a2 - a3 * a3);
        _sqrtR0 = nuR * Math.Sqrt(Math.Max(0, Radial(r0)));
        _dR0 = 4 * r0 * r0 * r0 + 2 * _c2 * r0 + _c1;
        _d2R0 = 12 * r0 * r0 + 2 * _c2;
        _d3R0 = 24 * r0;
        _d4R0 = 24;

        // θ: (d cosθ/dτ)² = a² (u+ − cos²θ)(cos²θ − u−)、a = 0 では (η + λ²)(u+ − cos²θ)
        double x0 = CosTheta0, sign = -nuTheta;   // d cosθ/dτ の符号
        double half = 0.5 * (a * a - eta - lambda * lambda);   // Δθ a²
        if (eta > 0)
        {
            double mUa2 = -half + Math.Sqrt(half * half + eta * a * a);   // −u− a² (a = 0 で η + λ²)
            _uPlus = eta / mUa2;
            _thetaKind = 1;
            _thetaM = -a * a * _uPlus / mUa2;   // u+/u− (≤ 0)
            _thetaRate = Math.Sqrt(mUa2);
            double s0 = Math.Clamp(x0 / Math.Sqrt(_uPlus), -1, 1);
            // cosθ = √u+ sn(w)、w = w0 + σ rate τ。sn の向き: 始点で cn > 0 (w0 ∈ [−K, K]) なので、cosθ が増えるなら σ = +1
            _thetaW0 = Carlson.F(Math.Asin(s0), _thetaM);
            _thetaSign = sign >= 0 ? 1 : -1;
        }
        else if (eta < 0 && a != 0)
        {
            double disc = Math.Sqrt(Math.Max(0, half * half + eta * a * a));
            double uP = (half + disc) / (a * a), uM = (half - disc) / (a * a);
            _uPlus = uP;
            _thetaKind = 2;
            _thetaM = 1 - uM / uP;
            _thetaRate = Math.Abs(a) * Math.Sqrt(uP);
            // |cosθ| = √u+ dn(w)、w ∈ [0, K] で dn は減る。dn(w0) = |x0|/√u+
            double s2 = Math.Clamp((1 - x0 * x0 / uP) / _thetaM, 0, 1);
            _thetaW0 = Carlson.F(Math.Asin(Math.Sqrt(s2)), _thetaM);
            double hemi = x0 >= 0 ? 1 : -1;
            // d|cosθ|/dτ = hemi · d cosθ/dτ。|cosθ| が減る ⇔ w が増える
            _thetaSign = hemi * sign <= 0 ? 1 : -1;
            CosTheta0 = x0;
        }
        else
        {
            _thetaKind = 0;   // η = 0 (赤道の光線) か、a = 0 で η ≤ 0
            _uPlus = 0;
        }
    }

    /// <summary>R(r)。</summary>
    public double Radial(double r) => ((r * r + _c2) * r + _c1) * r + _c0;

    /// <summary>R(r) = 0 の実根 (昇順)。</summary>
    public double[] RadialRoots()
    {
        // フェラーリの代わりに、R' の根で区切って二分法 (4 次式・高々 4 実根)
        var crit = new List<double>();
        // R'(r) = 4r³ + 2 c2 r + c1 の実根
        foreach (var c in CubicRoots(4, 0, 2 * _c2, _c1)) crit.Add(c);
        crit.Sort();
        double big = 4 * (1 + Math.Abs(_c2) + Math.Abs(_c1) + Math.Abs(_c0));
        var pts = new List<double> { -big };
        pts.AddRange(crit);
        pts.Add(big);
        var roots = new List<double>();
        for (int i = 0; i + 1 < pts.Count; i++)
        {
            double lo = pts[i], hi = pts[i + 1], flo = Radial(lo), fhi = Radial(hi);
            if (flo == 0) { roots.Add(lo); continue; }
            if (flo * fhi > 0) continue;
            for (int it = 0; it < 200 && hi - lo > 1e-15 * Math.Max(1, Math.Abs(lo)); it++)
            {
                double mid = 0.5 * (lo + hi), fm = Radial(mid);
                if (fm * flo > 0) { lo = mid; flo = fm; } else hi = mid;
            }
            roots.Add(0.5 * (lo + hi));
        }
        return [.. roots];
    }

    private static IEnumerable<double> CubicRoots(double a, double b, double c, double d)
    {
        // a t³ + c t + d (b = 0)
        double p = c / a, q = d / a, disc = q * q / 4 + p * p * p / 27;
        if (disc > 0)
        {
            double s = Math.Sqrt(disc);
            yield return Math.Cbrt(-q / 2 + s) + Math.Cbrt(-q / 2 - s);
            yield break;
        }
        double r = Math.Sqrt(-p / 3), ang = Math.Acos(Math.Clamp(-q / (2 * r * r * r), -1, 1)) / 3;
        for (int k = 0; k < 3; k++) yield return 2 * r * Math.Cos(ang - 2 * Math.PI * k / 3);
    }

    /// <summary>ミノ時間 τ の r。光線が無限遠に達する τ を越えると意味を持たない (分母が 0 を横切る)。</summary>
    public double RadiusAt(double tau)
    {
        if (tau == 0) return R0;
        _wp.Evaluate(tau, out double p, out double dp);
        double s = p - _d2R0 / 24;
        double num = -_sqrtR0 * dp + 0.5 * _dR0 * s + Radial(R0) * _d3R0 / 24;
        double den = 2 * s * s - Radial(R0) * _d4R0 / 48;
        return R0 + num / den;
    }

    /// <summary>ミノ時間 τ の cos θ。</summary>
    public double CosThetaAt(double tau)
    {
        switch (_thetaKind)
        {
            case 1:
                return Math.Sqrt(_uPlus) * Jacobi.Sn(_thetaW0 + _thetaSign * _thetaRate * tau, _thetaM);
            case 2:
                return Math.Sign(CosTheta0) * Math.Sqrt(_uPlus) * Jacobi.Dn(_thetaW0 + _thetaSign * _thetaRate * tau, _thetaM);
            default:
                if (A == 0 && Eta < 0) return double.NaN;   // 実の光線ではない
                return CosTheta0;
        }
    }

    // ---- φ と t (ボイヤー・リンキスト) ----

    /// <summary>dφ/dτ = a (r² + a² − aλ)/Δ − a + λ / sin²θ。</summary>
    public double PhiRate(double r, double cosTheta)
    {
        double delta = r * r - 2 * r + A * A, sin2 = 1 - cosTheta * cosTheta;
        return A * (r * r + A * A - A * Lambda) / delta - A + Lambda / sin2;
    }

    /// <summary>dt/dτ = (r² + a²)(r² + a² − aλ)/Δ + a (λ − a sin²θ)。</summary>
    public double TimeRate(double r, double cosTheta)
    {
        double delta = r * r - 2 * r + A * A, sin2 = 1 - cosTheta * cosTheta, ra = r * r + A * A;
        return ra * (ra - A * Lambda) / delta + A * (Lambda - A * sin2);
    }

    private static readonly double[] GaussX =
    [
        -0.9894009349916499, -0.9445750230732326, -0.8656312023878318, -0.7554044083550030, -0.6178762444026438, -0.4580167776572274, -0.2816035507792589, -0.0950125098376374,
        0.0950125098376374, 0.2816035507792589, 0.4580167776572274, 0.6178762444026438, 0.7554044083550030, 0.8656312023878318, 0.9445750230732326, 0.9894009349916499,
    ];
    private static readonly double[] GaussW =
    [
        0.0271524594117541, 0.0622535239386479, 0.0951585116824928, 0.1246289712555339, 0.1495959888165767, 0.1691565193950025, 0.1826034150449236, 0.1894506104550685,
        0.1894506104550685, 0.1826034150449236, 0.1691565193950025, 0.1495959888165767, 0.1246289712555339, 0.0951585116824928, 0.0622535239386479, 0.0271524594117541,
    ];

    /// <summary>
    /// τ0 から τ1 までの φ と t の増分。[τ0, τ1] を pieces 個に分け、それぞれ 16 点のガウス・ルジャンドルで積む。
    /// </summary>
    public (double DPhi, double DT) Advance(double tau0, double tau1, int pieces = 8)
    {
        double dphi = 0, dt = 0, h = (tau1 - tau0) / pieces;
        for (int k = 0; k < pieces; k++)
        {
            double mid = tau0 + (k + 0.5) * h, half = 0.5 * h;
            for (int i = 0; i < GaussX.Length; i++)
            {
                double t = mid + half * GaussX[i], r = RadiusAt(t), c = CosThetaAt(t);
                dphi += GaussW[i] * half * PhiRate(r, c);
                dt += GaussW[i] * half * TimeRate(r, c);
            }
        }
        return (dphi, dt);
    }

    /// <summary>
    /// r が target になる最初の τ (τ の向き dir = ±1 に、step ずつ進めて符号の変化を探し、二分法で詰める)。見つからなければ NaN。
    /// 無限遠 (r の極) を越えた所では r が負や小さな値に跳ぶので、r が 0 以下になったら打ち切る。
    /// </summary>
    public double FindRadius(double target, int dir, double step, int maxSteps = 100000)
    {
        double t0 = 0, f0 = R0 - target;
        for (int k = 1; k <= maxSteps; k++)
        {
            double t1 = dir * k * step, r1 = RadiusAt(t1), f1 = r1 - target;
            if (!(r1 > 0) || !double.IsFinite(r1)) return double.NaN;
            if (f0 == 0) return t0;
            if (f0 * f1 <= 0)
            {
                double lo = t0, hi = t1;
                for (int it = 0; it < 200 && Math.Abs(hi - lo) > 1e-16 * Math.Max(1, Math.Abs(lo)); it++)
                {
                    double m = 0.5 * (lo + hi), fm = RadiusAt(m) - target;
                    if (fm * f0 > 0) { lo = m; f0 = fm; } else hi = m;
                }
                return 0.5 * (lo + hi);
            }
            t0 = t1; f0 = f1;
        }
        return double.NaN;
    }
}
