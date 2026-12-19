using Env3D.Core.Mathematics;
using Env3D.Physics.Classical.Orbits;

namespace Env3D.Physics.Fluid.Sph;

/// <summary>
/// 圧縮性 SPH の気体 (設計 09 §1、S09-T04)。理想気体の状態方程式 p = (γ − 1) ρ u (u は単位質量の内部エネルギー)。
/// <list type="bullet">
/// <item>密度は和 ρ_i = Σ_j m_j W(r_ij, H_i)。核関数の半径は粒子ごとに H_i = η (m_i / ρ_i)^(1/3) (密度と一緒に数回の反復で決める)。
/// 密度が 8 倍違う衝撃波管で、薄い側も濃い側も同じ数の近傍で計算するため。</item>
/// <item>運動方程式とエネルギーの式は対称な核関数の勾配 ∇W̄_ij = (∇W(H_i) + ∇W(H_j)) / 2 で書く
/// (Monaghan 1992 の形。運動量と全エネルギー (運動 + 内部) が丸め誤差の範囲で保たれる)。</item>
/// <item>人工粘性 Π_ij (Monaghan 1992、α = 1、β = 2) で衝撃波を数粒子の幅に広げる。近似として登録 (09 §8)。</item>
/// <item>人工の熱伝導 (Price 2008、v_sig = √(|p_i − p_j| / ρ̄)) で接触不連続の圧力の跳ねを抑える。</item>
/// <item>時間積分はキック・ドリフト・キック (速度と内部エネルギーを半分ずつ)。粘性が速度に依存するので、力の計算には予測した速度を使う。</item>
/// <item>固定物の境界粒子 (任意): 体積 V_b を持つ壁の粒子。密度には ρ_i V_b W で寄与し (流体と同じ密度とみなす)、粒子には −2 (p_i / ρ_i) V_b ∇W の力を及ぼす (圧力の鏡映)。
/// 壁は動かないので、その力の仕事は同じ粒子の内部エネルギーに戻す (全エネルギーが保たれる)。</item>
/// </list>
/// </summary>
public sealed class CompressibleSphSolver
{
    public int Count => X.Length;
    public Vec3d[] X = [], V = [];
    /// <summary>単位質量の内部エネルギー u (J/kg)。</summary>
    public double[] U = [];
    public double[] Rho = [], Pressure = [], H = [], SoundSpeed = [];
    /// <summary>粒子の質量 (粒子ごと)。</summary>
    public double[] M = [];
    public double Gamma = 1.4;
    /// <summary>
    /// H = η (m/ρ)^(1/3) の η (近傍はおよそ 4π/3 η³ ≈ 140 個)。格子から始めて一方向に膨張した気体は、粒子の並びが向きによって違う (膨張の向きだけ間隔が広い)。
    /// η = 2.4 (近傍 60 個) ではその向きに核関数の中の列が少なく、密度を 10% 多く見積もって衝撃波管の中間の圧力が 0.45 (厳密解 0.30) になった。
    /// Wendland C2 は近傍を増やしても粒子が対になる不安定が起きない (Dehnen &amp; Aly 2012) ので、η = 3.2 にする。
    /// </summary>
    public double Eta = 3.2;
    public double ViscosityAlpha = 1, ViscosityBeta = 2, ConductivityAlpha = 1;
    /// <summary>
    /// CFL 数 (Δt ≤ C h_i / v_sig、h = H/2)。S09-T08 で 0.3 から 0.2 に: 真空へ広がる気体の全エネルギーの誤差は刻みの 2 乗で
    /// (C = 0.3 で 1.4e-3、0.15 で 3.7e-4)、V09-8 の 1e-3 に収めるため。
    /// </summary>
    public double Courant = 0.2;
    public Vec3d Gravity;
    public PeriodicBox? Periodic;
    /// <summary>境界粒子の位置とその体積。</summary>
    public Vec3d[] BX = [];
    public double BoundaryVolume;
    /// <summary>位置の更新の後に呼ぶ拘束 (固体の中へ入った粒子を表面へ戻す)。</summary>
    public Action<Vec3d[], Vec3d[]>? Constrain;
    public double Time;

    // ---- 降着円盤 (S09-T07) ----
    /// <summary>
    /// 重力源の質点 (中心天体など): ステップの初めの位置 SourceX・速度 SourceV と G M。ステップの中の時刻 τ では X + τ V にあるとする。
    /// 粒子は −G M r/|r|³ の加速度を受け、源は反作用 Σ m G M r/|r|³ を受ける (SourceImpulse にステップの力積)。
    /// </summary>
    public Vec3d[] SourceX = [], SourceV = [];
    public double[] SourceGM = [];
    /// <summary>直近のステップで源が気体から受けた力積 (N s)。気体の運動量の変化の反作用。</summary>
    public Vec3d[] SourceImpulse = [];

    /// <summary>
    /// 気体どうしの重力 (自己重力、0 なら使わない) の G と軟化の半径 h (3 次のスプライン、SplineSoftening。h より遠い対は厳密な 1/r²)。
    /// 粒子が DirectLimit 個までは直接総和 (力が対で釣り合い、運動量とエネルギーが丸めの誤差まで保たれる)、それより多ければ Barnes-Hut (θ = 0.3、力の誤差 ~1e-4)。
    /// </summary>
    public double SelfG, SelfSoftening;

    /// <summary>
    /// 光学的に薄い放射冷却 (null なら使わない): 粒子ごとのプランク平均の不透明度 κ (m²/kg) と定積比熱 c_v (J/(kg·K)、T = u / c_v)。
    /// 単位質量あたり 4 κ σ (T⁴ − T_env⁴) を放射で失う (周りの放射 T_env を吸う分を差し引く)。運動方程式と同じキック・ドリフト・キックで積分し、
    /// 刻みは冷える時間 (u − u_env) / 冷却率の CoolingCourant 倍以下。
    /// </summary>
    public double[]? Opacity;
    public double[] SpecificHeatV = [];
    public double EnvironmentTemperature;
    public double CoolingCourant = 0.05;
    /// <summary>放射で外へ出た熱の合計 (J)。</summary>
    public double Radiated;
    private double[] _cool = [];
    public const double StefanBoltzmann = 5.670374419e-8;
    public const int SelfGravityDirectLimit = 10000;
    private Vec3d[] _aSelf = [];

    private IAccelerationField SelfField() => N <= SelfGravityDirectLimit
        ? new DirectGravity(SelfG, SelfSoftening) { Spline = true } : new BarnesHut(SelfG, 0.3, SelfSoftening) { Spline = true };

    /// <summary>自己重力の位置エネルギー Σ_{i&lt;j} G m_i m_j φ(r_ij) (h より遠ければ φ = −1/r)。</summary>
    public double SelfPotential() => SelfG > 0 && N > 0 ? SelfField().Potential(new Particles(X, V, M)) : 0;
    /// <summary>
    /// 粒子ごとの物理的な (ずれの) 粘性 ν (m²/s、null ならなし)。Monaghan (2005) の形 a_i = Σ m_j ξ ν̄ / ρ̄ (v_ij·r_ij)/(r² + η²) ∇W̄_ij (ξ = 2(d + 2) = 10)。
    /// 力が粒子を結ぶ向きなので角運動量を保ち、剛体回転には働かない (円盤の α 粘性に使う)。散逸した運動エネルギーは内部エネルギーへ。
    /// </summary>
    public double[]? Nu;

    /// <summary>
    /// 粘性の項の離散化の補正 (S09-T07): 核関数の半径が間隔の η 倍のとき、和はずれの粘性を連続の値の N 倍に見積もる (η = 3.2 で約 0.93。
    /// 格子でも乱した並びでも 6〜8% 小さい)。格子の和 N = −5 Σ s_x² s_y² W'(s) / (s (s² + ε)) (間隔 1) で割る (液体の粘性の正規化と同じ考え)。
    /// </summary>
    public static double ShearNormalization(double eta)
    {
        var k = new WendlandC2(eta);
        int m = (int)Math.Ceiling(eta);
        double sum = 0, eps = 0.01 * 0.25 * eta * eta;
        for (int a = -m; a <= m; a++)
            for (int b = -m; b <= m; b++)
                for (int c = -m; c <= m; c++)
                {
                    double r = Math.Sqrt(a * a + b * b + c * c);
                    if (r == 0 || r >= eta) continue;
                    sum += (double)a * a * b * b * k.DwDr(r) / (r * (r * r + eps));
                }
        return -5 * sum;
    }
    /// <summary>
    /// バルサラの切り替え (Balsara 1995): 人工粘性に f = |∇·v| / (|∇·v| + |∇×v| + 1e-4 c/h) をかけ、圧縮 (衝撃波) では残し、ずれの流れ (円盤の回転) では弱める。
    /// 使わないと、ケプラー回転のずれで人工粘性が気体を温め続け、音速が回転の 7% ほどになって回転が 1% 遅くなった (S09-T07)。重力源があるとき使う。
    /// </summary>
    public bool Balsara;
    private double[] _balsara = [];
    private Vec3d[] _srcForce = [];
    private double[] _gSrc = [];
    private double _tau;

    /// <summary>核関数の半径の上限 (周期の向きは長さの 1/3 まで: 近傍探索のセルが 3 つ以上要る)。</summary>
    public double MaxH => Periodic is { } p
        ? Math.Min(Math.Min(p.X ? p.Size.X / 3 : double.PositiveInfinity, p.Y ? p.Size.Y / 3 : double.PositiveInfinity), p.Z ? p.Size.Z / 3 : double.PositiveInfinity)
        : double.PositiveInfinity;

    private readonly NeighborGrid _grid = new();
    private Vec3d[] _all = [], _acc = [], _vPred = [];
    private double[] _du = [], _bvol = [];
    private bool _forcesValid;

    public static CompressibleSphSolver Create(Vec3d[] x, double[] mass, double[] u, double gamma, Vec3d gravity,
        PeriodicBox? periodic = null, Vec3d[]? boundary = null, double boundaryVolume = 0, double? initialH = null, double eta = 3.2)
    {
        int n = x.Length;
        var s = new CompressibleSphSolver
        {
            X = x, V = new Vec3d[n], U = u, M = mass, Eta = eta, Gamma = gamma, Gravity = gravity, Periodic = periodic,
            BX = boundary ?? [], BoundaryVolume = boundaryVolume,
            Rho = new double[n], Pressure = new double[n], H = new double[n], SoundSpeed = new double[n],
        };
        s._acc = new Vec3d[n]; s._vPred = new Vec3d[n]; s._du = new double[n]; s._gSrc = new double[n];
        // 最初の H の目安: 指定がなければ最も近い粒子までの距離 (総当たりは避け、質量と全体の範囲から見積もる)
        double h0 = initialH ?? s.Eta * EstimateSpacing(x);
        Array.Fill(s.H, h0);
        s.UpdateDensity(iterations: 6);
        return s;
    }

    private static double EstimateSpacing(Vec3d[] x)
    {
        if (x.Length < 2) return 1;
        var min = x[0]; var max = x[0];
        foreach (var p in x) { min = new Vec3d(Math.Min(min.X, p.X), Math.Min(min.Y, p.Y), Math.Min(min.Z, p.Z)); max = new Vec3d(Math.Max(max.X, p.X), Math.Max(max.Y, p.Y), Math.Max(max.Z, p.Z)); }
        var e = max - min;
        double vol = Math.Max(e.X, 1e-12) * Math.Max(e.Y, 1e-12) * Math.Max(e.Z, 1e-12);
        return Math.Cbrt(vol / x.Length);
    }

    private int N => X.Length;

    /// <summary>近傍を作り直し、密度と核関数の半径を反復で決め、圧力と音速を求める。</summary>
    public void UpdateDensity(int iterations = 3)
    {
        int n = N;
        // 近傍は 1 回だけ作る (粒子ごとに H の 1.2 倍で探し、反復で H が少し増えても足りるように)。足りなければ作り直す
        BuildNeighbors();
        for (int it = 0; it < iterations; it++)
        {
            bool last = it == iterations - 1;
            Parallel.For(0, n, i =>
            {
                var k = new WendlandC2(H[i]);
                double rho = 0, bsum = 0;
                foreach (int j in _grid.Of(i))
                {
                    double r = _grid.Delta(X[i], _all[j]).Length;
                    if (r >= H[i]) continue;
                    if (j < n) rho += M[j] * k.W(r); else bsum += BoundaryVolume * k.W(r);
                }
                // 壁は流体と同じ密度とみなす: ρ = Σ m W + ρ Σ V_b W
                rho /= Math.Max(1 - bsum, 0.25);
                Rho[i] = rho;
                if (!last) H[i] = Math.Min(Eta * Math.Cbrt(M[i] / rho), MaxH);
            });
            if (last) break;
            // H が探索の半径を超えた粒子があれば作り直す (反復を 1 回足す)
            bool over = false;
            for (int i = 0; i < n; i++) if (H[i] > _radius[i]) { over = true; break; }
            if (over) { BuildNeighbors(); if (iterations < 20) iterations++; }
        }
        for (int i = 0; i < n; i++)
        {
            Pressure[i] = (Gamma - 1) * Rho[i] * U[i];
            SoundSpeed[i] = Math.Sqrt(Gamma * Math.Max(Pressure[i], 0) / Rho[i]);
        }
        _forcesValid = false;
    }

    private double[] _radius = [];

    /// <summary>
    /// 近傍を粒子ごとの半径 1.2 H_i で作る (境界粒子は 0: 流体の粒子から集めるだけ)。一様な半径 (H の最大値) で作ると、
    /// 密度の比が 8 の衝撃波管では濃い側の粒子の近傍が 8 倍、真空へ広がる気体では外側の大きな H に引きずられて全体が近傍になった。
    /// </summary>
    private void BuildNeighbors()
    {
        int n = N, nb = BX.Length;
        if (_all.Length != n + nb) _all = new Vec3d[n + nb];
        if (_radius.Length != n + nb) _radius = new double[n + nb];
        Array.Copy(X, _all, n);
        Array.Copy(BX, 0, _all, n, nb);
        for (int i = 0; i < n; i++) _radius[i] = Math.Min(1.2 * H[i], MaxH);
        _grid.Build(_all, _radius, Periodic);
    }

    /// <summary>加速度と内部エネルギーの変化率 (速度は vel)。近傍・密度は最新であること。</summary>
    private void ComputeRates(Vec3d[] vel)
    {
        int n = N;
        double av = ViscosityAlpha, bv = ViscosityBeta, ac = ConductivityAlpha;
        int ns = SourceGM.Length;
        var nu = Nu;
        double xi = nu is null ? 0 : 10 / ShearNormalization(Eta);
        if (_gSrc.Length != n) _gSrc = new double[n];
        bool self = SelfG > 0 && n > 1;
        if (self)
        {
            if (_aSelf.Length != n) _aSelf = new Vec3d[n];
            SelfField().Accelerations(new Particles(X, vel.Length == n ? vel : V, M), _aSelf);
        }
        if (Balsara)
        {
            if (_balsara.Length != n) _balsara = new double[n];
            Parallel.For(0, n, i =>
            {
                var ki = new WendlandC2(H[i]);
                double div = 0; var curl = Vec3d.Zero;
                foreach (int j in _grid.Of(i))
                {
                    if (j == i || j >= n) continue;
                    var r = _grid.Delta(X[i], _all[j]);
                    double rl = r.Length;
                    if (rl >= H[i] || rl == 0) continue;
                    var gw = ki.Gradient(r);
                    var vij = vel[i] - vel[j];
                    div -= M[j] * Vec3d.Dot(vij, gw);
                    curl += M[j] * Vec3d.Cross(vij, gw);
                }
                div = Math.Abs(div) / Rho[i]; double c = curl.Length / Rho[i];
                _balsara[i] = div / (div + c + 1e-4 * SoundSpeed[i] / (0.5 * H[i]) + 1e-300);
            });
        }
        var bal = Balsara ? _balsara : null;
        bool gravSig = self || ns > 0 || Gravity != Vec3d.Zero;
        var kap = Opacity is { } ok && ok.Length == n ? ok : null;
        if (kap is not null && _cool.Length != n) _cool = new double[n];
        double te4 = Math.Pow(EnvironmentTemperature, 4);
        Parallel.For(0, n, i =>
        {
            var ki = new WendlandC2(H[i]);
            double pi = Pressure[i] / (Rho[i] * Rho[i]);
            var a = Gravity;
            double du = 0;
            if (ns > 0 || self)
            {
                var gs = self ? _aSelf[i] : Vec3d.Zero;
                for (int k = 0; k < ns; k++)
                {
                    var r = X[i] - (SourceX[k] + _tau * SourceV[k]);
                    double r2 = r.LengthSquared;
                    if (r2 > 0) gs -= (SourceGM[k] / (r2 * Math.Sqrt(r2))) * r;
                }
                a += gs;
                _gSrc[i] = gs.Length;
            }
            foreach (int j in _grid.Of(i))
            {
                if (j == i) continue;
                var r = _grid.Delta(X[i], _all[j]);
                double rl = r.Length;
                if (j >= n)
                {
                    // 壁: 圧力の鏡映 (p_b = p_i, ρ_b = ρ_i, m_b = ρ_i V_b)。壁は動かないので、力の仕事はすべて粒子 i の内部エネルギーに返す (全エネルギーが保たれる)
                    if (rl < H[i] && rl > 0)
                    {
                        var gb = (2 * Pressure[i] / Rho[i] * BoundaryVolume) * ki.Gradient(r);
                        a -= gb;
                        du += Vec3d.Dot(vel[i], gb);
                    }
                    continue;
                }
                if (rl >= Math.Max(H[i], H[j]) || rl == 0) continue;
                var g = 0.5 * (ki.Gradient(r) + new WendlandC2(H[j]).Gradient(r));
                var vij = vel[i] - vel[j];
                double vr = Vec3d.Dot(vij, r);
                double rhoBar = 0.5 * (Rho[i] + Rho[j]);
                double visc = 0;
                if (vr < 0)
                {
                    double hb = 0.25 * (H[i] + H[j]);   // h = H/2 の平均
                    double mu = hb * vr / (rl * rl + 0.01 * hb * hb);
                    double cb = 0.5 * (SoundSpeed[i] + SoundSpeed[j]);
                    visc = (-av * cb * mu + bv * mu * mu) / rhoBar;
                    if (bal is not null) visc *= 0.5 * (bal[i] + bal[j]);
                }
                double pj = Pressure[j] / (Rho[j] * Rho[j]);
                double f = pi + pj + visc;
                a -= (M[j] * f) * g;
                if (nu is not null && (nu[i] > 0 || nu[j] > 0))
                {
                    // 物理的な粘性 (Monaghan 2005、ξ = 10): 粒子を結ぶ向きの力。加熱 −½ m C (v_ij·∇W̄) ≥ 0
                    double hb = 0.25 * (H[i] + H[j]);
                    double c = xi * 0.5 * (nu[i] + nu[j]) / rhoBar * vr / (rl * rl + 0.01 * hb * hb);
                    a += (M[j] * c) * g;
                    du -= 0.5 * M[j] * c * Vec3d.Dot(vij, g);
                }
                // エネルギー: 圧力の仕事 (対称形) と人工粘性の加熱を半分ずつ
                du += 0.5 * M[j] * f * Vec3d.Dot(vij, g);
                if (ac > 0)
                {
                    // 人工の熱伝導 (Price 2008): Σ m α v_sig (u_i − u_j) / ρ̄ (r̂·∇W̄)。
                    // 重力があるときは v_sig = |v_ij·r̂| (Wadsley ら 2008、Price ら 2018)。静水圧平衡では圧力の勾配が常にあり、√(|Δp|/ρ̄) は
                    // 熱を中心から外へ流し続ける (ポリトロープの星が 3 単位時間で中心の密度 +72% に潰れた)
                    double vsig = gravSig ? Math.Abs(vr) / rl : Math.Sqrt(Math.Abs(Pressure[i] - Pressure[j]) / rhoBar);
                    du += M[j] * ac * vsig * (U[i] - U[j]) / rhoBar * Vec3d.Dot(r, g) / rl;
                }
            }
            if (kap is not null)
            {
                // u は圧力から (ステップの終わりの計算では U はキックの途中の値に戻してあり、圧力が予測した u を持つ)
                double t = Pressure[i] / ((Gamma - 1) * Rho[i]) / SpecificHeatV[i], t2 = t * t;
                _cool[i] = 4 * kap[i] * StefanBoltzmann * (t2 * t2 - te4);
                du -= _cool[i];
            }
            _acc[i] = a;
            _du[i] = du;
        });
        // 源が受ける力 (粒子の重力の反作用、同じ位置で)
        if (_srcForce.Length != ns) _srcForce = new Vec3d[ns];
        for (int k = 0; k < ns; k++)
        {
            var xk = SourceX[k] + _tau * SourceV[k];
            var fk = Vec3d.Zero;
            for (int i = 0; i < n; i++)
            {
                var r = X[i] - xk;
                double r2 = r.LengthSquared;
                if (r2 > 0) fk += (M[i] * SourceGM[k] / (r2 * Math.Sqrt(r2))) * r;
            }
            _srcForce[k] = fk;
        }
        _forcesValid = true;
    }

    /// <summary>1 ステップ (キック・ドリフト・キック)。</summary>
    public void Step(double dt)
    {
        int n = N;
        _tau = 0;
        if (!_forcesValid || _srcForce.Length != SourceGM.Length) ComputeRates(V);
        double hdt = 0.5 * dt;
        if (SourceImpulse.Length != SourceGM.Length) SourceImpulse = new Vec3d[SourceGM.Length];
        for (int k = 0; k < SourceGM.Length; k++) SourceImpulse[k] = hdt * _srcForce[k];
        AddRadiated(hdt);
        for (int i = 0; i < n; i++)
        {
            V[i] += hdt * _acc[i];
            U[i] = Math.Max(U[i] + hdt * _du[i], 0);
            X[i] += dt * V[i];
            if (Periodic is { } p) X[i] = p.Wrap(X[i]);
        }
        Constrain?.Invoke(X, V);
        UpdateDensity();
        // 予測した速度 (粘性の計算用) と内部エネルギーで、ステップの終わりの変化率
        var uHalf = (double[])U.Clone();
        for (int i = 0; i < n; i++)
        {
            _vPred[i] = V[i] + hdt * _acc[i];
            U[i] = Math.Max(U[i] + hdt * _du[i], 0);
            Pressure[i] = (Gamma - 1) * Rho[i] * U[i];
            SoundSpeed[i] = Math.Sqrt(Gamma * Pressure[i] / Rho[i]);
        }
        Array.Copy(uHalf, U, n);
        _tau = dt;
        ComputeRates(_vPred);
        for (int k = 0; k < SourceGM.Length; k++) SourceImpulse[k] += hdt * _srcForce[k];
        AddRadiated(hdt);
        for (int i = 0; i < n; i++)
        {
            V[i] += hdt * _acc[i];
            U[i] = Math.Max(U[i] + hdt * _du[i], 0);
            Pressure[i] = (Gamma - 1) * Rho[i] * U[i];
            SoundSpeed[i] = Math.Sqrt(Gamma * Pressure[i] / Rho[i]);
        }
        // 冷却率はステップの終わりの (予測ではなく確定した) u で求め直す。予測の u のままだと次の最初のキックが 1 次の精度になり、
        // 一様な気体の冷え方が厳密な解から温度の変化の 0.9% ずれた
        if (Opacity is { } kap && kap.Length == n && _cool.Length == n)
        {
            double te4 = Math.Pow(EnvironmentTemperature, 4);
            for (int i = 0; i < n; i++)
            {
                double t = U[i] / SpecificHeatV[i], t2 = t * t, c = 4 * kap[i] * StefanBoltzmann * (t2 * t2 - te4);
                _du[i] += _cool[i] - c;
                _cool[i] = c;
            }
        }
        Time += dt;
    }

    private void AddRadiated(double hdt)
    {
        if (Opacity is not { } k || k.Length != N || _cool.Length != N) return;
        double q = 0;
        for (int i = 0; i < N; i++) q += M[i] * _cool[i];
        Radiated += hdt * q;
    }

    /// <summary>CFL 条件: min_i C h_i / (c_i + |v_i| + 1.2 (α c_i)) (h = H/2)、と内部エネルギーが半分以上変わらない条件。</summary>
    public double MaxStableDt()
    {
        // 放射冷却の制限は変化率を使うので、まだなければ求める (Step は同じ値を使い回すので結果は変わらない)
        if (!_forcesValid && Opacity is not null && N > 0) ComputeRates(V);
        double dt = double.PositiveInfinity;
        for (int i = 0; i < N; i++)
        {
            double vs = SoundSpeed[i] * (1 + 1.2 * ViscosityAlpha) + V[i].Length;
            if (vs > 0) dt = Math.Min(dt, Courant * 0.5 * H[i] / vs);
            if (_forcesValid && _du[i] < 0 && U[i] > 0) dt = Math.Min(dt, 0.5 * U[i] / -_du[i]);
            // 質点の重力と自己重力: 自由落下で h の一部しか進まない (Δt ≤ C √(h / |g|))
            if (_gSrc.Length == N && _gSrc[i] > 0) dt = Math.Min(dt, Courant * Math.Sqrt(0.5 * H[i] / _gSrc[i]));
            // 物理的な粘性: 0.125 h² / ν
            if (Nu is { } nu && nu[i] > 0) dt = Math.Min(dt, 0.125 * 0.25 * H[i] * H[i] / nu[i]);
            // 放射冷却: 周りの温度へ近づく時間の一部 (u − u_env)/冷却率。T_env の近くでは緩和の時間 c_v / (16 κ σ T³) に近づく
            if (_forcesValid && Opacity is { } kp && kp.Length == N && _cool.Length == N && _cool[i] != 0)
            {
                double ue = EnvironmentTemperature * SpecificHeatV[i];
                dt = Math.Min(dt, CoolingCourant * Math.Max(Math.Abs(U[i] - ue), 1e-3 * U[i]) / Math.Abs(_cool[i]));
            }
        }
        return dt;
    }

    public double KineticEnergy() { double e = 0; for (int i = 0; i < N; i++) e += 0.5 * M[i] * V[i].LengthSquared; return e; }
    public double InternalEnergy() { double e = 0; for (int i = 0; i < N; i++) e += M[i] * U[i]; return e; }
    public Vec3d Momentum() { var p = Vec3d.Zero; for (int i = 0; i < N; i++) p += M[i] * V[i]; return p; }

    /// <summary>状態を d へ写す (続きの計算がビット一致するよう、ステップの終わりの変化率も)。d は同じ粒子の数で作ったもの。</summary>
    public void CopyTo(CompressibleSphSolver d)
    {
        Array.Copy(X, d.X, N); Array.Copy(V, d.V, N); Array.Copy(U, d.U, N); Array.Copy(H, d.H, N);
        Array.Copy(Rho, d.Rho, N); Array.Copy(Pressure, d.Pressure, N); Array.Copy(SoundSpeed, d.SoundSpeed, N);
        Array.Copy(_acc, d._acc, N); Array.Copy(_du, d._du, N); d._forcesValid = _forcesValid;
        d.Gravity = Gravity; d.Time = Time; d.Eta = Eta; d.SelfG = SelfG; d.SelfSoftening = SelfSoftening;
        d.Opacity = (double[]?)Opacity?.Clone(); d.SpecificHeatV = (double[])SpecificHeatV.Clone(); d.EnvironmentTemperature = EnvironmentTemperature;
        d.CoolingCourant = CoolingCourant; d.Radiated = Radiated; d._cool = (double[])_cool.Clone();
        d._srcForce = (Vec3d[])_srcForce.Clone(); d._gSrc = (double[])_gSrc.Clone();
    }

    /// <summary>外から U・V を書き換えた後に呼ぶ: 圧力と音速を U から作り直し、変化率を次のステップの初めに求め直す。</summary>
    public void Refresh()
    {
        for (int i = 0; i < N; i++)
        {
            Pressure[i] = (Gamma - 1) * Rho[i] * U[i];
            SoundSpeed[i] = Math.Sqrt(Gamma * Math.Max(Pressure[i], 0) / Rho[i]);
        }
        _forcesValid = false;
    }

    /// <summary>源が受けている力 (直近の変化率の計算の時点。スナップショット用)。</summary>
    public Vec3d[] SourceForce { get => _srcForce; set => _srcForce = value; }
    /// <summary>粒子ごとの放射の冷却率 (直近の変化率の計算の時点、W/kg。スナップショット用)。</summary>
    public double[] Cooling { get => _cool; set => _cool = value; }
    /// <summary>粒子ごとの源の重力の大きさ (刻みの制限に使う。スナップショット用)。</summary>
    public double[] SourceGravity { get => _gSrc; set => _gSrc = value; }

    /// <summary>
    /// 粒子を取り除く (S09-T07: 吸い込み)。残りの順は保つ。近傍・密度は作り直し、変化率は次のステップの初めに求め直す。
    /// </summary>
    public void Remove(bool[] remove)
    {
        int n = N, m = 0;
        for (int i = 0; i < n; i++)
        {
            if (remove[i]) continue;
            X[m] = X[i]; V[m] = V[i]; U[m] = U[i]; M[m] = M[i]; H[m] = H[i]; Rho[m] = Rho[i];
            if (Opacity is { } k && k.Length == n) { k[m] = k[i]; SpecificHeatV[m] = SpecificHeatV[i]; }
            m++;
        }
        if (m == n) return;
        X = X[..m]; V = V[..m]; U = U[..m]; M = M[..m]; H = H[..m]; Rho = Rho[..m];
        Pressure = new double[m]; SoundSpeed = new double[m];
        _acc = new Vec3d[m]; _vPred = new Vec3d[m]; _du = new double[m]; _gSrc = new double[m];
        if (Nu is { Length: > 0 }) Nu = new double[m];
        if (Opacity is { } kk && kk.Length == n) { Opacity = kk[..m]; SpecificHeatV = SpecificHeatV[..m]; }
        _cool = [];
        UpdateDensity();
    }

    /// <summary>スナップショットの 1 粒子の値の数 (位置 3・速度 3・u・H・ρ・加速度 3・du/dt)。</summary>
    public const int SnapshotStride = 13;

    public double[] Save()
    {
        if (!_forcesValid) ComputeRates(V);
        var b = new double[N * SnapshotStride];
        for (int i = 0; i < N; i++)
        {
            int o = SnapshotStride * i;
            b[o] = X[i].X; b[o + 1] = X[i].Y; b[o + 2] = X[i].Z; b[o + 3] = V[i].X; b[o + 4] = V[i].Y; b[o + 5] = V[i].Z;
            b[o + 6] = U[i]; b[o + 7] = H[i]; b[o + 8] = Rho[i]; b[o + 9] = _acc[i].X; b[o + 10] = _acc[i].Y; b[o + 11] = _acc[i].Z; b[o + 12] = _du[i];
        }
        return b;
    }

    /// <summary>mass を渡すと、粒子の数をスナップショットに合わせる (吸い込みで減ったとき)。</summary>
    public void Load(double[] b, double[]? mass = null)
    {
        if (mass is not null && b.Length == mass.Length * SnapshotStride && mass.Length != N)
        {
            int m = mass.Length;
            X = new Vec3d[m]; V = new Vec3d[m]; U = new double[m]; M = (double[])mass.Clone(); H = new double[m]; Rho = new double[m];
            Pressure = new double[m]; SoundSpeed = new double[m]; _acc = new Vec3d[m]; _vPred = new Vec3d[m]; _du = new double[m]; _gSrc = new double[m];
        }
        if (b.Length != N * SnapshotStride) throw new InvalidDataException("気体の粒子の数がシーンと合いません");
        for (int i = 0; i < N; i++)
        {
            int o = SnapshotStride * i;
            X[i] = new Vec3d(b[o], b[o + 1], b[o + 2]); V[i] = new Vec3d(b[o + 3], b[o + 4], b[o + 5]);
            U[i] = b[o + 6]; H[i] = b[o + 7]; Rho[i] = b[o + 8]; _acc[i] = new Vec3d(b[o + 9], b[o + 10], b[o + 11]); _du[i] = b[o + 12];
            Pressure[i] = (Gamma - 1) * Rho[i] * U[i];
            SoundSpeed[i] = Math.Sqrt(Gamma * Math.Max(Pressure[i], 0) / Rho[i]);
        }
        _forcesValid = true;
    }
}
