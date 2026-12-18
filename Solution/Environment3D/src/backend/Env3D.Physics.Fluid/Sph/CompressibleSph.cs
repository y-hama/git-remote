using Env3D.Core.Mathematics;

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
    /// <summary>CFL 数 (Δt ≤ C h_i / v_sig、h = H/2)。</summary>
    public double Courant = 0.3;
    public Vec3d Gravity;
    public PeriodicBox? Periodic;
    /// <summary>境界粒子の位置とその体積。</summary>
    public Vec3d[] BX = [];
    public double BoundaryVolume;
    /// <summary>位置の更新の後に呼ぶ拘束 (固体の中へ入った粒子を表面へ戻す)。</summary>
    public Action<Vec3d[], Vec3d[]>? Constrain;
    public double Time;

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
        s._acc = new Vec3d[n]; s._vPred = new Vec3d[n]; s._du = new double[n];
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
        // 近傍は 1 回だけ作る (H の最大値の 1.2 倍で探し、反復で H が少し増えても足りるように)。足りなければ作り直す
        double hmax = 0;
        for (int i = 0; i < n; i++) hmax = Math.Max(hmax, H[i]);
        BuildNeighbors(Math.Min(1.2 * hmax, MaxH));
        double cap = _grid.H;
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
            // H が探索の半径を超えたら作り直す (反復を 1 回足す)
            double hm = 0;
            for (int i = 0; i < n; i++) hm = Math.Max(hm, H[i]);
            if (hm > cap) { BuildNeighbors(Math.Min(1.2 * hm, MaxH)); cap = _grid.H; for (int i = 0; i < n; i++) H[i] = Math.Min(H[i], cap); if (iterations < 20) iterations++; }
        }
        for (int i = 0; i < n; i++)
        {
            Pressure[i] = (Gamma - 1) * Rho[i] * U[i];
            SoundSpeed[i] = Math.Sqrt(Gamma * Math.Max(Pressure[i], 0) / Rho[i]);
        }
        _forcesValid = false;
    }

    private void BuildNeighbors(double h)
    {
        int n = N, nb = BX.Length;
        if (_all.Length != n + nb) _all = new Vec3d[n + nb];
        Array.Copy(X, _all, n);
        Array.Copy(BX, 0, _all, n, nb);
        _grid.Build(_all, h, Periodic);
    }

    /// <summary>加速度と内部エネルギーの変化率 (速度は vel)。近傍・密度は最新であること。</summary>
    private void ComputeRates(Vec3d[] vel)
    {
        int n = N;
        double av = ViscosityAlpha, bv = ViscosityBeta, ac = ConductivityAlpha;
        Parallel.For(0, n, i =>
        {
            var ki = new WendlandC2(H[i]);
            double pi = Pressure[i] / (Rho[i] * Rho[i]);
            var a = Gravity;
            double du = 0;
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
                }
                double pj = Pressure[j] / (Rho[j] * Rho[j]);
                double f = pi + pj + visc;
                a -= (M[j] * f) * g;
                // エネルギー: 圧力の仕事 (対称形) と人工粘性の加熱を半分ずつ
                du += 0.5 * M[j] * f * Vec3d.Dot(vij, g);
                if (ac > 0)
                {
                    // 人工の熱伝導 (Price 2008): Σ m α v_sig (u_i − u_j) / ρ̄ (r̂·∇W̄)
                    double vsig = Math.Sqrt(Math.Abs(Pressure[i] - Pressure[j]) / rhoBar);
                    du += M[j] * ac * vsig * (U[i] - U[j]) / rhoBar * Vec3d.Dot(r, g) / rl;
                }
            }
            _acc[i] = a;
            _du[i] = du;
        });
        _forcesValid = true;
    }

    /// <summary>1 ステップ (キック・ドリフト・キック)。</summary>
    public void Step(double dt)
    {
        int n = N;
        if (!_forcesValid) ComputeRates(V);
        double hdt = 0.5 * dt;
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
        ComputeRates(_vPred);
        for (int i = 0; i < n; i++)
        {
            V[i] += hdt * _acc[i];
            U[i] = Math.Max(U[i] + hdt * _du[i], 0);
            Pressure[i] = (Gamma - 1) * Rho[i] * U[i];
            SoundSpeed[i] = Math.Sqrt(Gamma * Pressure[i] / Rho[i]);
        }
        Time += dt;
    }

    /// <summary>CFL 条件: min_i C h_i / (c_i + |v_i| + 1.2 (α c_i)) (h = H/2)、と内部エネルギーが半分以上変わらない条件。</summary>
    public double MaxStableDt()
    {
        double dt = double.PositiveInfinity;
        for (int i = 0; i < N; i++)
        {
            double vs = SoundSpeed[i] * (1 + 1.2 * ViscosityAlpha) + V[i].Length;
            if (vs > 0) dt = Math.Min(dt, Courant * 0.5 * H[i] / vs);
            if (_forcesValid && _du[i] < 0 && U[i] > 0) dt = Math.Min(dt, 0.5 * U[i] / -_du[i]);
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
        d.Gravity = Gravity; d.Time = Time; d.Eta = Eta;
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

    public void Load(double[] b)
    {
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
