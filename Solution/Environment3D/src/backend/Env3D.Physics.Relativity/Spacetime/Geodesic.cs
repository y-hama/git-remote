using Env3D.Core.Mathematics;
using Env3D.Physics.Relativity.Integration;

namespace Env3D.Physics.Relativity.Spacetime;

/// <summary>
/// カー・シルト座標の時間的測地線 (設計 10 §2.2)。状態 (t, x, y, z, u^t, u^x, u^y, u^z) を固有時 τ で DOP853 (倍精度・誤差制御) で積分する。
/// 座標時刻 t での位置は、t を越えた刻みの中を密な出力で求める (積分は刻みの終わりのまま続けるので、問い合わせが精度を落とさない)。
/// 規格化 g_μν u^μ u^ν = −1 は直さない (監視するだけ。直すと誤差が隠れる)。
/// </summary>
public sealed class Geodesic
{
    public KerrSchild Spacetime { get; }
    private readonly Dop853 _ode;
    /// <summary>地平線 (r ≤ r₊) を越えたか。越えたら以後は進めない。</summary>
    public bool Captured { get; private set; }

    public Geodesic(KerrSchild spacetime, double t, Vec3d x, ReadOnlySpan<double> u, double rtol = 1e-12, double atol = 1e-14)
    {
        Spacetime = spacetime;
        Span<double> y = [t, x.X, x.Y, x.Z, u[0], u[1], u[2], u[3]];
        _ode = new Dop853(8, Rhs, 0, y) { RelativeTolerance = rtol, AbsoluteTolerance = atol };
        _ode.Reset(0, y);
    }

    /// <summary>座標の速度 v = dx/dt から u^μ = u^t (1, v) を作る (u^t は規格化から)。光速以上なら例外。</summary>
    public static double[] FourVelocity(KerrSchild st, Vec3d x, Vec3d v)
    {
        Span<double> g = stackalloc double[16];
        st.Metric(x, g);
        Span<double> w = [1, v.X, v.Y, v.Z];
        double s = 0;
        for (int m = 0; m < 4; m++) for (int n = 0; n < 4; n++) s += g[4 * m + n] * w[m] * w[n];
        if (!(s < 0)) throw new ArgumentException("速度が光速以上 (または地平線の内側で静止できない)");
        double ut = 1 / Math.Sqrt(-s);
        return [ut, ut * v.X, ut * v.Y, ut * v.Z];
    }

    private void Rhs(double tau, ReadOnlySpan<double> y, Span<double> dy)
    {
        var x = new Vec3d(y[1], y[2], y[3]);
        for (int m = 0; m < 4; m++) dy[m] = y[4 + m];
        Spacetime.GeodesicAcceleration(x, y[4..], dy[4..]);
    }

    public double Tau => _ode.T;
    /// <summary>直近の刻みの終わりの状態 (t, x, y, z, u^t, u^x, u^y, u^z)。</summary>
    public ReadOnlySpan<double> State => _ode.Y;
    public Dop853 Integrator => _ode;

    /// <summary>1 刻み進める。地平線を越えたら Captured にして false。</summary>
    public bool Step(double tauBound = double.PositiveInfinity)
    {
        if (Captured) return false;
        if (!_ode.Step(tauBound)) { Captured = true; return false; }
        var x = new Vec3d(_ode.Y[1], _ode.Y[2], _ode.Y[3]);
        if (Spacetime.R(x) <= Spacetime.HorizonRadius * (1 + 1e-9)) { Captured = true; return false; }
        return true;
    }

    /// <summary>
    /// 座標時刻 t まで進め、その時刻の状態を out に書く (t は刻みの中を密な出力から二分法で τ を求める)。地平線を越えたら false。
    /// </summary>
    public bool AdvanceToCoordinateTime(double t, Span<double> state) => AdvanceToCoordinateTime(t, state, out _);

    /// <summary>座標時刻 t まで進め、その時刻の状態と固有時 τ を返す。地平線を越えたら false。</summary>
    public bool AdvanceToCoordinateTime(double t, Span<double> state, out double tau)
    {
        tau = _ode.T;
        while (_ode.Y[0] < t) if (!Step()) return false;
        // t(τ) は単調に増える (u^t > 0、地平線の外)。[TOld, T] で t を挟む
        double lo = _ode.TOld, hi = _ode.T;
        Span<double> s = stackalloc double[8];
        _ode.Interpolate(lo, s);
        if (s[0] >= t) { s.CopyTo(state); tau = lo; return true; }
        for (int it = 0; it < 200 && hi - lo > 1e-15 * Math.Max(1, Math.Abs(hi)); it++)
        {
            double mid = 0.5 * (lo + hi);
            _ode.Interpolate(mid, s);
            if (s[0] < t) lo = mid; else hi = mid;
        }
        _ode.Interpolate(hi, state);
        tau = hi;
        return true;
    }

    /// <summary>保存に要る数 (積分の途中の状態 + 吸い込まれたか)。</summary>
    public int SavedLength => _ode.SavedLength + 1;

    public void Save(Span<double> dst)
    {
        _ode.Save(dst);
        dst[_ode.SavedLength] = Captured ? 1 : 0;
    }

    public void Load(ReadOnlySpan<double> src)
    {
        _ode.Load(src);
        Captured = src[_ode.SavedLength] != 0;
    }

    /// <summary>密な出力: 直近の刻みの中の τ の状態。</summary>
    public void Interpolate(double tau, Span<double> state) => _ode.Interpolate(tau, state);
}

/// <summary>カー時空の測地線の保存量 (設計 10 §7: gr.energy・gr.angularMomentum・カーター定数)。</summary>
public static class KerrInvariants
{
    /// <summary>
    /// E = −u_t、L_z = x u_y − y u_x (回転のキリング・ベクトル (−y, x, 0) との内積)、
    /// カーター定数 Q = p_θ² + cos²θ (a² (μ² − E²) + L_z² / sin²θ) (μ² = −g_μν u^μ u^ν)。
    /// θ はボイヤー・リンキストの θ (z = r cos θ)。p_θ = u_μ ∂x^μ/∂θ (r・φ 一定。x + i y ∝ sin θ なので (∂x/∂θ, ∂y/∂θ) = cot θ (x, y)、∂z/∂θ = −r sin θ)。
    /// </summary>
    public static (double E, double Lz, double Q, double Norm) Of(KerrSchild st, Vec3d x, ReadOnlySpan<double> u)
    {
        Span<double> low = stackalloc double[4];
        st.Lower(x, u, low);
        double norm = 0;
        for (int m = 0; m < 4; m++) norm += low[m] * u[m];
        double e = -low[0], lz = x.X * low[2] - x.Y * low[1];
        double r = st.R(x), cos = x.Z / r, sin2 = Math.Max(1 - cos * cos, 1e-300), sin = Math.Sqrt(sin2);
        double pTh = cos / sin * (x.X * low[1] + x.Y * low[2]) - r * sin * low[3];
        double mu2 = -norm, a = st.A;
        double q = pTh * pTh + cos * cos * (a * a * (mu2 - e * e) + lz * lz / sin2);
        return (e, lz, q, norm);
    }
}
