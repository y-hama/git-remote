using Env3D.Core.Mathematics;

namespace Env3D.Physics.Fluid.Sph;

/// <summary>
/// DFSPH (Bender &amp; Koschier 2015、設計 09 §2) の液体。固定の境界粒子 (Akinci ら 2012) で壁を表す。
/// 1 ステップ: 非圧力の力 (重力・粘性) → 密度を一定にする圧力の解決 → 位置の更新 → 近傍探索・密度・係数 α → 速度の発散を 0 にする解決。
/// 粘性は Morris の層流の式 (10 ν Σ (m/ρ) (v_ij·r_ij)/(r² + 0.01H²) ∇W)。圧力は p = κ ρ (κ は各反復の和)。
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
    /// (圧縮だけを直すと解が無い)。このときは目標をその時点の平均の密度にし、膨張も直す。
    /// </summary>
    public bool ClosedDomain;
    public bool TargetMeanDensity = false;
    /// <summary>閉じた領域でのヤコビ法の緩和係数。</summary>
    public double Relaxation = 0.5;
    /// <summary>
    /// 粒子の位置のずらし (Xu ら 2009): 内部の粒子を δr = C |v|max Δt Σ_j (r̄² / r_ij²) n_ij だけ動かし (r̄ は近傍との平均の距離、n_ij は j から i への向き)、
    /// 粒子が対になったり列に並んだりするのを防ぐ。表面の近く (近傍の体積の和が 0.9 未満) では行わない。0 で無効。
    /// </summary>
    public double ShiftingCoefficient = 0;
    /// <summary>
    /// 背景の圧力 (Pa、閉じた領域用)。一様な圧力は連続体の運動を変えないが、SPH の粒子どうしの力を斥力にして、
    /// 負の圧力の所で粒子が固まる不安定 (引張不安定) を防ぐ。0 で無効。
    /// </summary>
    public double BackgroundPressure;
    private Vec3d[] _shift = [];
    public int LastDensityIterations, LastDivergenceIterations;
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
        s.ComputePsi();
        s.Rho = new double[x.Length]; s.Alpha = new double[x.Length]; s.Pressure = new double[x.Length];
        s._kappa = new double[x.Length]; s._rhoStar = new double[x.Length]; s._kappaV = new double[x.Length]; s._acc = new Vec3d[x.Length];
        s.UpdateNeighbors();
        return s;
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
        for (int i = 0; i < n; i++) V[i] -= dt * _acc[i];
    }

    /// <summary>1 ステップ進める。</summary>
    public void Step(double dt)
    {
        int n = N;
        Array.Clear(Pressure);
        // 1. 非圧力の力 (重力・粘性)
        Parallel.For(0, n, i =>
        {
            var a = Gravity;
            if (Nu > 0)
            {
                var visc = Vec3d.Zero;
                double eps = 0.01 * Kernel.H * Kernel.H;
                foreach (int j in _grid.Of(i))
                {
                    if (j == i) continue;
                    var r = _grid.Delta(X[i], _all[j]);
                    var g = Kernel.Gradient(r);
                    var vij = V[i] - (j < n ? V[j] : BV[j - n]);
                    double vol = j < n ? Mass / Rho[j] : Psi[j - n] / Rho0;
                    visc += (vol * Vec3d.Dot(vij, r) / (r.LengthSquared + eps)) * g;
                }
                a += 10 * Nu * visc;
            }
            if (BackgroundPressure > 0)
            {
                var pb = Vec3d.Zero;
                double ri = BackgroundPressure / (Rho[i] * Rho[i]);
                foreach (int j in _grid.Of(i))
                {
                    if (j == i) continue;
                    var g = Kernel.Gradient(_grid.Delta(X[i], _all[j]));
                    pb += j < n ? (Mass * (ri + BackgroundPressure / (Rho[j] * Rho[j]))) * g : (Psi[j - n] * ri) * g;
                }
                a -= pb;
            }
            _acc[i] = a;
        });
        for (int i = 0; i < n; i++) V[i] += dt * _acc[i];
        // 2. 密度を一定にする解決
        SolveDensity(dt);
        // 3. 位置
        for (int i = 0; i < n; i++)
        {
            X[i] += dt * V[i];
            if (Periodic is { } p) X[i] = p.Wrap(X[i]);
        }
        // 4. 近傍・密度・α
        UpdateNeighbors();
        if (ShiftingCoefficient > 0) { Shift(dt); UpdateNeighbors(); }
        // 5. 発散を 0 にする解決
        SolveDivergence(dt);
    }

    private void Shift(double dt)
    {
        int n = N;
        if (_shift.Length != n) _shift = new Vec3d[n];
        double vmax = 0;
        for (int i = 0; i < n; i++) vmax = Math.Max(vmax, V[i].Length);
        double coef = ShiftingCoefficient * vmax * dt, limit = 0.1 * Spacing;
        Parallel.For(0, n, i =>
        {
            double c = 0, rbar = 0; int cnt = 0;
            foreach (int j in _grid.Of(i))
            {
                var r = _grid.Delta(X[i], _all[j]);
                double vol = j < n ? Mass / Rho[j] : Psi[j - n] / Rho0;
                c += vol * Kernel.W(r.Length);
                if (j != i) { rbar += r.Length; cnt++; }
            }
            if (c < 0.9 || cnt == 0) { _shift[i] = Vec3d.Zero; return; }
            rbar /= cnt;
            var sum = Vec3d.Zero;
            foreach (int j in _grid.Of(i))
            {
                if (j == i) continue;
                var r = _grid.Delta(X[i], _all[j]);
                double l2 = r.LengthSquared;
                if (l2 > 0) sum += (rbar * rbar / l2 / Math.Sqrt(l2)) * r;
            }
            var d = coef * sum;
            double len = d.Length;
            _shift[i] = len > limit ? d * (limit / len) : d;
        });
        for (int i = 0; i < n; i++)
        {
            X[i] += _shift[i];
            if (Periodic is { } p) X[i] = p.Wrap(X[i]);
        }
    }

    private void SolveDensity(double dt)
    {
        int n = N;
        int it = 0;
        double err = 0, target = Rho0;
        if (ClosedDomain && TargetMeanDensity) { target = 0; for (int i = 0; i < n; i++) target += Rho[i]; target /= Math.Max(n, 1); }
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
            it++;
        }
        LastDivergenceIterations = it; LastDivergenceError = err;
    }

    /// <summary>CFL 条件 (0.4 H / 最大の速さ) と粘性の条件 (0.125 h² / ν、h = H/2) の小さい方。</summary>
    public double MaxStableDt()
    {
        double vmax = 0;
        for (int i = 0; i < N; i++) vmax = Math.Max(vmax, V[i].Length);
        double dt = vmax > 0 ? 0.4 * Kernel.H / vmax : double.PositiveInfinity;
        if (Nu > 0) dt = Math.Min(dt, 0.125 * 0.25 * Kernel.H * Kernel.H / Nu);
        return dt;
    }

    public double KineticEnergy()
    {
        double e = 0;
        for (int i = 0; i < N; i++) e += 0.5 * Mass * V[i].LengthSquared;
        return e;
    }
}
