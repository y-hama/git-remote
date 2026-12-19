using Env3D.Core.Mathematics;

namespace Env3D.Physics.Fluid.Sph;

/// <summary>
/// DFSPH (Bender &amp; Koschier 2015、設計 09 §2) の液体。固定の境界粒子 (Akinci ら 2012) で壁を表す。
/// 1 ステップ: 非圧力の力 (重力・粘性) → 密度を一定にする圧力の解決 → 位置の更新 → 近傍探索・密度・係数 α → 速度の発散を 0 にする解決。
/// 粘性は Morris ら (1997) の層流の式 2ν Σ (m/ρ_j) (r_ij·∇W)/(r² + 0.01H²) v_ij を、格子の上で 2 次の場 (ラプラシアン 2) を正しく与えるように
/// 1 つの定数 (ViscosityNormalization、作るときに格子の和で求める) で割ったもの。圧力は p = κ ρ (κ は各反復の和)。
/// </summary>
public sealed class DfsphSolver
{
    /// <summary>核関数の半径と粒子間隔の比の既定値。</summary>
    public const double DefaultKernelRatio = 2;
    public int Count => X.Length;
    public Vec3d[] X = [], V = [];
    public double[] Rho = [], Alpha = [], Pressure = [];
    /// <summary>流体の粒子の質量 (すべて同じ)。</summary>
    public double Mass;
    public double Rho0 = 1000, Nu, Spacing;
    public Vec3d Gravity;
    /// <summary>粒子ごとの重力の倍率 1 − β (T − T0) (自然対流のブシネスク近似)。空なら 1。</summary>
    public double[] GravityScale = [];
    /// <summary>境界粒子の位置・速度と ψ (= ρ0 V_b、Akinci)。</summary>
    public Vec3d[] BX = [], BV = [];
    public double[] Psi = [];
    public PeriodicBox? Periodic;
    public WendlandC2 Kernel;
    /// <summary>密度・発散の解決の許容 (相対、平均)。</summary>
    public double DensityTolerance = 1e-3, DivergenceTolerance = 1e-3;
    public int MaxIterations = 100, MinIterations = 2;
    /// <summary>
    /// 自由表面のない閉じた領域 (周期境界の検証)。並びが乱れると SPH の平均の密度は ρ0 から少しずれ、すべての粒子を ρ0 にはできない
    /// (圧縮だけを直すと解が無い。例: 格子の列どうしがずれると全体の密度が一様に変わり、速度では直せない)。
    /// このときは目標をその時点の平均の密度にし、膨張も直す。
    /// </summary>
    public bool ClosedDomain;

    /// <summary>閉じた領域でのヤコビ法の緩和係数。</summary>
    public double Relaxation = 0.5;
    /// <summary>
    /// 輸送速度 (Transport Velocity Formulation、Adami ら 2013)。粒子の位置は運動量の速度 v ではなく ṽ = v + Δt a_b で動かす。
    /// a_b = −(p_b / m_i) Σ_j (V_i² + V_j²) ∇W_ij は一様な背景の圧力 p_b による力で、粒子の並びの乱れ (数密度のむら) を均す。
    /// 運動量には p_b を入れず、代わりに付加応力 A = ρ v ⊗ (ṽ − v) の発散を加える。閉じた領域の流れ (ポアズイユ流・渦) で格子由来の散逸を防ぐ。
    /// </summary>
    public bool TransportVelocity;
    /// <summary>背景の圧力 p_b = TransportPressureFactor × ρ0 U² (U は ReferenceSpeed、0 なら今の最大の速さ)。Adami の p_b = ρ0 c²、c = 10 U に合わせ既定 100。</summary>
    public double TransportPressureFactor = 100;
    public double ReferenceSpeed;
    private Vec3d[] _dvt = [];
    /// <summary>
    /// 位置の更新の後に呼ぶ拘束 (固体の中へ入った粒子を表面へ戻す)。境界粒子だけでは、孤立した粒子・薄い飛沫は壁から ρ0 の半分ほどの密度しか受けず
    /// (圧縮だけを直すので) 押し返されずに抜けることがあるための安全策。
    /// </summary>
    public Action<Vec3d[], Vec3d[]>? Constrain;
    /// <summary>粘性で使う境界粒子の速度 (滑りなし: Adami ら 2012、2 v_b − 近くの流体の速度の補間)。</summary>
    private Vec3d[] _bvVisc = [];
    public int LastDensityIterations, LastDivergenceIterations;

    // ---- 動く境界 (S09-T03: 剛体との連成) ----
    /// <summary>境界粒子 MovingStart 以降は動く物体の表面。位置・速度は MoveBoundary が決める。</summary>
    public int MovingStart = int.MaxValue;
    /// <summary>位置の更新の後、近傍を作り直す前に呼ぶ (動く境界粒子をステップの終わりの位置・速度へ)。引数は刻み。</summary>
    public Action<double>? MoveBoundary;
    /// <summary>
    /// 動く境界粒子が流体から受けた力積 (N s) を、その時の境界粒子の位置 (BX) のまま渡す。1 ステップに 3 回
    /// (粘性: ステップの初めの位置、密度の解決: 初めの位置、発散の解決: 終わりの位置)。配列は MovingStart からの番号。
    /// 流体の粒子が境界から受けた運動量の変化の反作用 (作用・反作用で、流体と物体の運動量の和が保たれる)。
    /// </summary>
    public Action<Vec3d[]>? BoundaryImpulses;
    private Vec3d[] _bImp = [];
    private double[] _kSum = [];

    private bool HasMoving => MovingStart < BX.Length && BoundaryImpulses is not null;

    /// <summary>
    /// 動く境界粒子 b への圧力の力積 Σ_i m (dt/G) ψ_b (K_i/ρ_i) ∇W(x_i − x_b) (K は解決の反復で足した κ の和。ApplyKappa の反作用)。
    /// </summary>
    private void PressureImpulses(double[] kSum, double dt)
    {
        int n = N, nb = BX.Length, m0 = MovingStart;
        if (_bImp.Length != nb - m0) _bImp = new Vec3d[nb - m0];
        double f = dt / GradientNormalization;
        Parallel.For(m0, nb, b =>
        {
            var j = Vec3d.Zero;
            foreach (int i in _grid.Of(n + b))
            {
                if (i >= n) continue;
                j += (Mass * f * Psi[b] * kSum[i] / Rho[i]) * Kernel.Gradient(_grid.Delta(X[i], BX[b]));
            }
            _bImp[b - m0] = j;
        });
        BoundaryImpulses!(_bImp);
    }

    /// <summary>動く境界粒子への粘性の力積 (流体の粒子が受ける粘性の加速度の反作用)。</summary>
    private void ViscousImpulses(double dt)
    {
        int n = N, nb = BX.Length, m0 = MovingStart;
        if (_bImp.Length != nb - m0) _bImp = new Vec3d[nb - m0];
        double eps = 0.01 * Kernel.H * Kernel.H, c = 2 * Nu / ViscosityNormalization;
        Parallel.For(m0, nb, b =>
        {
            var j = Vec3d.Zero;
            double vol = Psi[b] / Rho0;
            foreach (int i in _grid.Of(n + b))
            {
                if (i >= n) continue;
                var r = _grid.Delta(X[i], BX[b]);
                double rl = r.Length;
                j -= (Mass * dt * c * vol * rl * Kernel.DwDr(rl) / (rl * rl + eps)) * (V[i] - _bvVisc[b]);
            }
            _bImp[b - m0] = j;
        });
        BoundaryImpulses!(_bImp);
    }
    public double LastDensityError, LastDivergenceError;

    private readonly NeighborGrid _grid = new();
    private Vec3d[] _all = [];
    private double[] _kappa = [], _rhoStar = [], _kappaV = [];
    private Vec3d[] _acc = [];

    /// <summary>核関数の半径 H = kernelRatio × 粒子間隔 (粒子の質量は格子に並べたときの内部の密度が ρ0 になるように決める)。</summary>
    public static DfsphSolver Create(Vec3d[] x, double spacing, double rho0, double nu, Vec3d gravity, Vec3d[]? boundary = null, PeriodicBox? periodic = null,
        double kernelRatio = DefaultKernelRatio)
    {
        var s = new DfsphSolver
        {
            X = x, V = new Vec3d[x.Length], Rho0 = rho0, Nu = nu, Spacing = spacing, Gravity = gravity, Kernel = new WendlandC2(kernelRatio * spacing), Periodic = periodic,
            BX = boundary ?? [], BV = new Vec3d[boundary?.Length ?? 0],
        };
        s.Mass = rho0 / LatticeSum(s.Kernel, spacing);
        s.ViscosityNormalization = LaplacianNormalization(s.Kernel, spacing);
        s.GradientNormalization = GradientNormalizationOf(s.Kernel, spacing);
        s.ComputePsi();
        s.Rho = new double[x.Length]; s.Alpha = new double[x.Length]; s.Pressure = new double[x.Length];
        s._kappa = new double[x.Length]; s._rhoStar = new double[x.Length]; s._kappaV = new double[x.Length]; s._acc = new Vec3d[x.Length];
        s.UpdateNeighbors();
        return s;
    }

    /// <summary>粘性の式を 2 次の場 f = y² に当てたときの値 / 2 (正確なら 1)。単純立方格子、体積 V = 1/Σ W。</summary>
    public double ViscosityNormalization = 1;

    /// <summary>圧力の勾配の式を 1 次の場 f = y に当てたときの値 (正確なら 1)。単純立方格子。</summary>
    public double GradientNormalization = 1;

    public static double GradientNormalizationOf(WendlandC2 k, double d)
    {
        int m = (int)Math.Ceiling(k.H / d);
        double vol = 1 / LatticeSum(k, d), sum = 0;
        for (int a = -m; a <= m; a++) for (int b = -m; b <= m; b++) for (int c = -m; c <= m; c++)
        {
            double r = Math.Sqrt(a * a + b * b + c * c) * d;
            if (r == 0 || r >= k.H) continue;
            double y = b * d;
            sum += vol * y * y * -k.DwDr(r) / r;
        }
        return sum;
    }

    public static double LaplacianNormalization(WendlandC2 k, double d)
    {
        int m = (int)Math.Ceiling(k.H / d);
        double vol = 1 / LatticeSum(k, d), eps = 0.01 * k.H * k.H, sum = 0;
        for (int a = -m; a <= m; a++) for (int b = -m; b <= m; b++) for (int c = -m; c <= m; c++)
        {
            double r = Math.Sqrt(a * a + b * b + c * c) * d;
            if (r == 0 || r >= k.H) continue;
            double y = b * d;
            sum += vol * (r * k.DwDr(r)) / (r * r + eps) * (-y * y);   // f_i − f_j (i は原点)
        }
        return 2 * sum / 2;
    }

    /// <summary>単純立方格子の Σ_j W(|x_i − x_j|) (自分を含む)。</summary>
    public static double LatticeSum(WendlandC2 k, double d)
    {
        int m = (int)Math.Ceiling(k.H / d);
        double sum = 0;
        for (int a = -m; a <= m; a++) for (int b = -m; b <= m; b++) for (int c = -m; c <= m; c++) sum += k.W(Math.Sqrt(a * a + b * b + c * c) * d);
        return sum;
    }

    /// <summary>
    /// 境界粒子の ψ_b。境界は流体と同じ間隔で 2 層以上に並べる (固定物の表面から内側へ) ので、流体の粒子と同じ体積 (ψ = m) とする。
    /// (Akinci の ρ0 / Σ_k W_bk は 1 層の薄い壁のための式で、厚い壁では壁の際の密度が 2 倍近くになる。)
    /// </summary>
    private void ComputePsi()
    {
        Psi = new double[BX.Length];
        Array.Fill(Psi, Mass);
    }

    private int N => X.Length;
    private bool IsBoundary(int j) => j >= N;
    private Vec3d PosOf(int j) => j < N ? X[j] : BX[j - N];

    /// <summary>近傍 (流体と境界をまとめて)・密度・係数 α を作り直す。</summary>
    public void UpdateNeighbors()
    {
        int n = N, nb = BX.Length;
        if (_all.Length != n + nb) _all = new Vec3d[n + nb];
        Array.Copy(X, _all, n);
        Array.Copy(BX, 0, _all, n, nb);
        _grid.Build(_all, Kernel.H, Periodic);
        Parallel.For(0, n, i =>
        {
            double rho = 0;
            Vec3d sumGrad = Vec3d.Zero; double sumSq = 0;
            foreach (int j in _grid.Of(i))
            {
                var r = _grid.Delta(X[i], _all[j]);
                double w = Kernel.W(r.Length);
                var g = Kernel.Gradient(r);
                if (j < n)
                {
                    rho += Mass * w;
                    var mg = Mass * g;
                    sumGrad += mg;
                    if (j != i) sumSq += mg.LengthSquared;
                }
                else
                {
                    rho += Psi[j - n] * w;
                    sumGrad += Psi[j - n] * g;
                }
            }
            Rho[i] = rho;
            double denom = sumGrad.LengthSquared + sumSq;
            Alpha[i] = denom > 1e-9 * Mass * Mass / Math.Pow(Kernel.H, 8) ? rho / denom : 0;
        });
    }

    /// <summary>粒子 i の Dρ/Dt = Σ m (v_i − v_j)·∇W + Σ ψ (v_i − v_b)·∇W。</summary>
    private double DensityRate(int i)
    {
        int n = N;
        double d = 0;
        foreach (int j in _grid.Of(i))
        {
            if (j == i) continue;
            var g = Kernel.Gradient(_grid.Delta(X[i], _all[j]));
            d += j < n ? Mass * Vec3d.Dot(V[i] - V[j], g) : Psi[j - n] * Vec3d.Dot(V[i] - BV[j - n], g);
        }
        return d;
    }

    /// <summary>κ による速度の修正 v_i −= dt Σ m (κ_i/ρ_i + κ_j/ρ_j) ∇W + dt Σ ψ (κ_i/ρ_i) ∇W。</summary>
    private void ApplyKappa(double[] kappa, double dt)
    {
        int n = N;
        Parallel.For(0, n, i =>
        {
            double ki = kappa[i] / Rho[i];
            var dv = Vec3d.Zero;
            foreach (int j in _grid.Of(i))
            {
                if (j == i) continue;
                var g = Kernel.Gradient(_grid.Delta(X[i], _all[j]));
                if (j < n) dv += (Mass * (ki + kappa[j] / Rho[j])) * g;
                else dv += (Psi[j - n] * ki) * g;
            }
            _acc[i] = dv;
        });
        double f = dt / GradientNormalization;
        for (int i = 0; i < n; i++) V[i] -= f * _acc[i];
    }

    /// <summary>1 ステップ進める。</summary>
    public void Step(double dt)
    {
        int n = N;
        Array.Clear(Pressure);
        // 1. 非圧力の力 (重力・粘性)
        if (Nu > 0) NoSlipVelocities();
        Parallel.For(0, n, i =>
        {
            var a = GravityScale.Length == n ? GravityScale[i] * Gravity : Gravity;
            if (Nu > 0)
            {
                var visc = Vec3d.Zero;
                double eps = 0.01 * Kernel.H * Kernel.H;
                foreach (int j in _grid.Of(i))
                {
                    if (j == i) continue;
                    var r = _grid.Delta(X[i], _all[j]);
                    double rl = r.Length;
                    var vij = V[i] - (j < n ? V[j] : _bvVisc[j - n]);
                    double vol = j < n ? Mass / Rho[j] : Psi[j - n] / Rho0;
                    visc += (vol * rl * Kernel.DwDr(rl) / (rl * rl + eps)) * vij;
                }
                a += (2 * Nu / ViscosityNormalization) * visc;
            }
            if (TransportVelocity && _dvt.Length == n)
            {
                // 付加応力 A = ρ v ⊗ (ṽ − v) の発散: (1/m_i) Σ (V_i² A_i + V_j² A_j) · ∇W
                var div = Vec3d.Zero;
                double vi = Mass / Rho[i];
                foreach (int j in _grid.Of(i))
                {
                    if (j == i || j >= n) continue;
                    var g = Kernel.Gradient(_grid.Delta(X[i], _all[j]));
                    double vj = Mass / Rho[j];
                    div += vi * vi * Rho[i] * Vec3d.Dot(_dvt[i], g) * V[i] + vj * vj * Rho[j] * Vec3d.Dot(_dvt[j], g) * V[j];
                }
                a += div / Mass;
            }
            _acc[i] = a;
        });
        if (HasMoving && Nu > 0) ViscousImpulses(dt);
        for (int i = 0; i < n; i++) V[i] += dt * _acc[i];
        // 2. 密度を一定にする解決
        SolveDensity(dt);
        if (HasMoving) PressureImpulses(_kSum, dt);
        // 3. 位置 (輸送速度なら ṽ = v + Δt a_b で動かす)
        if (TransportVelocity) ComputeTransport(dt);
        for (int i = 0; i < n; i++)
        {
            X[i] += dt * (TransportVelocity ? V[i] + _dvt[i] : V[i]);
            if (Periodic is { } p) X[i] = p.Wrap(X[i]);
        }
        MoveBoundary?.Invoke(dt);
        Constrain?.Invoke(X, V);
        // 4. 近傍・密度・α
        UpdateNeighbors();
        // 5. 発散を 0 にする解決
        SolveDivergence(dt);
        if (HasMoving) PressureImpulses(_kSum, dt);
    }

    /// <summary>ṽ − v = Δt a_b、a_b = −(p_b / m_i) Σ_j (V_i² + V_j²) ∇W_ij (境界は V_b = ψ/ρ0)。</summary>
    private void ComputeTransport(double dt)
    {
        int n = N;
        if (_dvt.Length != n) _dvt = new Vec3d[n];
        double u = ReferenceSpeed;
        if (!(u > 0)) for (int i = 0; i < n; i++) u = Math.Max(u, V[i].Length);
        double pb = TransportPressureFactor * Rho0 * u * u;
        Parallel.For(0, n, i =>
        {
            double vi = Mass / Rho[i];
            var sum = Vec3d.Zero;
            foreach (int j in _grid.Of(i))
            {
                if (j == i) continue;
                var g = Kernel.Gradient(_grid.Delta(X[i], _all[j]));
                double vj = j < n ? Mass / Rho[j] : Psi[j - n] / Rho0;
                sum += (vi * vi + vj * vj) * g;
            }
            _dvt[i] = (-dt * pb / Mass) * sum;
        });
    }

    private void NoSlipVelocities()
    {
        int n = N, nb = BX.Length;
        if (_bvVisc.Length != nb) _bvVisc = new Vec3d[nb];
        Parallel.For(0, nb, b =>
        {
            double sw = 0; var sv = Vec3d.Zero;
            foreach (int j in _grid.Of(n + b))
            {
                if (j >= n) continue;
                double w = Kernel.W(_grid.Delta(BX[b], X[j]).Length);
                sw += w; sv += w * V[j];
            }
            _bvVisc[b] = sw > 0 ? 2 * BV[b] - sv / sw : BV[b];
        });
    }

    private void SolveDensity(double dt)
    {
        int n = N;
        int it = 0;
        double err = 0, target = Rho0;
        if (HasMoving) { if (_kSum.Length != n) _kSum = new double[n]; Array.Clear(_kSum); }
        if (ClosedDomain) { target = 0; for (int i = 0; i < n; i++) target += Rho[i]; target /= Math.Max(n, 1); }
        while (it < MaxIterations)
        {
            Parallel.For(0, n, i =>
            {
                double rs = Rho[i] + dt * DensityRate(i);
                _rhoStar[i] = rs;
                _kappa[i] = (ClosedDomain ? Relaxation * (rs - target) : Math.Max(rs - target, 0)) / (dt * dt) * Alpha[i];
            });
            err = 0;
            for (int i = 0; i < n; i++) err += ClosedDomain ? Math.Abs(_rhoStar[i] - target) : Math.Max(_rhoStar[i] - target, 0);
            err /= Math.Max(n, 1) * Rho0;
            if (err <= DensityTolerance && it >= MinIterations) break;
            ApplyKappa(_kappa, dt);
            if (HasMoving) for (int i = 0; i < n; i++) _kSum[i] += _kappa[i];
            for (int i = 0; i < n; i++) Pressure[i] += _kappa[i] * Rho[i];
            it++;
        }
        LastDensityIterations = it; LastDensityError = err;
    }

    private void SolveDivergence(double dt)
    {
        int n = N;
        int it = 0;
        double err = 0;
        if (HasMoving) { if (_kSum.Length != n) _kSum = new double[n]; Array.Clear(_kSum); }
        while (it < MaxIterations)
        {
            Parallel.For(0, n, i =>
            {
                double d = DensityRate(i);
                if (!ClosedDomain) d = Math.Max(d, 0);
                _rhoStar[i] = Math.Abs(d);
                _kappaV[i] = (ClosedDomain ? Relaxation : 1) * d / dt * Alpha[i];   // 両方の符号を直すときはヤコビ法が行き過ぎるので緩和 0.5
            });
            err = 0;
            for (int i = 0; i < n; i++) err += _rhoStar[i];
            err = err * dt / (Math.Max(n, 1) * Rho0);
            if (err <= DivergenceTolerance && it >= MinIterations) break;
            ApplyKappa(_kappaV, dt);
            if (HasMoving) for (int i = 0; i < n; i++) _kSum[i] += _kappaV[i];
            it++;
        }
        LastDivergenceIterations = it; LastDivergenceError = err;
    }

    /// <summary>熱拡散の安定条件に使う最大の温度拡散率 (m²/s、S09-T05)。0 なら制限しない。</summary>
    public double MaxDiffusivity;
    private double[] _dE = [], _adT = [], _adW = [], _adQ = [], _lapN = [];

    /// <summary>
    /// 熱伝導 (S09-T05、Cleary と Monaghan 1999): 粒子 i のエネルギーの変化 dE_i = Δt V_i Σ_j V_j K_ij (T_i − T_j) r·∇W / (r² + η²) / (格子の正規化)。
    /// K_ij = 4 k_i k_j / (k_i + k_j) (流体どうしは 2k)。境界粒子は温度 bT を持ち、受け取った熱 (J) を bHeat に書く。bK が 0 なら断熱。
    /// 境界の物体は一様な温度 (剛体の集中定数・固定物の熱の溜め) なので、物体の内側の抵抗を 0 として K = 4k (物体の熱伝導率を無限大とした調和平均)。
    /// 物体の熱伝導率を使った調和平均にすると、境界粒子が表面から d/2 内側にあるぶん余分な抵抗が付き、壁の間の定常の勾配が 6/7 になった。
    /// 対ごとに逆符号の同じ量なので、流体と境界の熱の和は保たれる。陽解法 (今の近傍と密度を使う)。
    /// 断熱の境界 (bK = 0、自然対流の検証): 境界粒子を除くと壁の際の粒子の核関数の台が欠けて、壁に沿った伝導が弱くなる (立方体の容器のヌセルト数が 18% 小さかった)。
    /// そこで断熱の境界粒子には近くの液体の温度の核関数の重みの平均 (シェパード) を持たせ、液体どうしと同じ K = 2k で熱をやり取りし、
    /// 境界粒子に入った熱の合計を同じ重みで近くの液体の粒子へ戻す (壁へは熱が出ない、熱の和は保たれる)。
    /// </summary>
    public void ConductHeat(double[] T, double c, double k, double dt, double[] bT, double[] bK, double[] bHeat)
    {
        int n = N, nb = BX.Length;
        if (_dE.Length != n) _dE = new double[n];
        if (_adT.Length != nb) { _adT = new double[nb]; _adW = new double[nb]; _adQ = new double[nb]; }
        double eps = 0.01 * Kernel.H * Kernel.H;
        // 粒子ごとの正規化 N_i = −(1/3) Σ_j V_j r² F_ij (等方な 2 次の場 |r|² のラプラシアン 6 を正しく出す倍率。格子では ViscosityNormalization に一致)。
        // 重力で粒子の並びが乱れると格子の定数では伝導が弱くなった (立方体の容器の伝導だけの Nu が 0.95) ので、対ごとに両端の平均で割る (熱の和は保たれる)
        if (_lapN.Length != n) _lapN = new double[n];
        Parallel.For(0, n, i =>
        {
            double s = 0;
            foreach (int j in _grid.Of(i))
            {
                if (j == i) continue;
                var r = _grid.Delta(X[i], PosOf(j));
                double r2 = r.LengthSquared;
                if (r2 == 0) continue;
                double rl = Math.Sqrt(r2), vol = j < n ? Mass / Rho[j] : Psi[j - n] / Rho0;
                s += vol * r2 * (rl * Kernel.DwDr(rl) / (r2 + eps));
            }
            _lapN[i] = s < 0 ? -s / 3 : ViscosityNormalization;
        });
        // 断熱の境界粒子の温度 (近くの液体のシェパードの平均)
        Parallel.For(0, nb, b =>
        {
            _adW[b] = 0; _adQ[b] = 0;
            if (bK[b] > 0) return;
            double w = 0, t = 0;
            foreach (int i in _grid.Of(n + b))
            {
                if (i >= n) continue;
                double wi = Kernel.W(_grid.Delta(X[i], BX[b]).Length);
                w += wi; t += wi * T[i];
            }
            _adW[b] = w; _adT[b] = w > 0 ? t / w : 0;
        });
        Parallel.For(0, n, i =>
        {
            double e = 0;
            foreach (int j in _grid.Of(i))
            {
                if (j == i) continue;
                var r = _grid.Delta(X[i], PosOf(j));
                double rl = r.Length;
                if (rl == 0) continue;
                double f = rl * Kernel.DwDr(rl) / (rl * rl + eps);
                if (j < n) e += Mass / Rho[j] * 2 * k * (T[i] - T[j]) * f / (0.5 * (_lapN[i] + _lapN[j]));
                else
                {
                    int b = j - n;
                    if (bK[b] > 0) e += Psi[b] / Rho0 * (4 * k) * (T[i] - bT[b]) * f / _lapN[i];
                    else if (_adW[b] > 0) e += Psi[b] / Rho0 * (2 * k) * (T[i] - _adT[b]) * f / _lapN[i];
                }
            }
            _dE[i] = dt * Mass / Rho[i] * e;
        });
        Parallel.For(0, nb, b =>
        {
            if (!(bK[b] > 0) && !(_adW[b] > 0)) { bHeat[b] = 0; return; }
            bool ad = !(bK[b] > 0);
            double kk = ad ? 2 * k : 4 * k, q = 0, tb = ad ? _adT[b] : bT[b];
            foreach (int i in _grid.Of(n + b))
            {
                if (i >= n) continue;
                var r = _grid.Delta(X[i], BX[b]);
                double rl = r.Length;
                if (rl == 0) continue;
                q -= dt * Mass / Rho[i] * (Psi[b] / Rho0) * kk * (T[i] - tb) * (rl * Kernel.DwDr(rl) / (rl * rl + eps)) / _lapN[i];
            }
            if (ad) { _adQ[b] = q; bHeat[b] = 0; } else bHeat[b] = q;
        });
        // 断熱の境界粒子に入った熱を、温度を決めたのと同じ重みで近くの液体へ戻す
        Parallel.For(0, n, i =>
        {
            double back = 0;
            foreach (int j in _grid.Of(i))
            {
                if (j < n) continue;
                int b = j - n;
                if (_adQ[b] == 0) continue;
                back += Kernel.W(_grid.Delta(X[i], BX[b]).Length) / _adW[b] * _adQ[b];
            }
            _dE[i] += back;
        });
        double mc = Mass * c;
        for (int i = 0; i < n; i++) T[i] += _dE[i] / mc;
    }

    /// <summary>CFL 条件 (0.4 H / 最大の速さ) と粘性・熱拡散の条件 (0.125 h² / ν、h = H/2) の小さい方。</summary>
    public double MaxStableDt()
    {
        double vmax = 0;
        for (int i = 0; i < N; i++) vmax = Math.Max(vmax, V[i].Length);
        double dt = vmax > 0 ? 0.4 * Kernel.H / vmax : double.PositiveInfinity;
        if (Nu > 0) dt = Math.Min(dt, 0.125 * 0.25 * Kernel.H * Kernel.H / Nu);
        if (MaxDiffusivity > 0) dt = Math.Min(dt, 0.125 * 0.25 * Kernel.H * Kernel.H / MaxDiffusivity);
        return dt;
    }

    public double KineticEnergy()
    {
        double e = 0;
        for (int i = 0; i < N; i++) e += 0.5 * Mass * V[i].LengthSquared;
        return e;
    }
}
