using C = Env3D.Physics.Relativity.Integration.Dop853Coefficients;

namespace Env3D.Physics.Relativity.Integration;

/// <summary>
/// 誤差制御付きの 8 次のルンゲ・クッタ (Dormand-Prince 8(5,3)、DOP853) と 7 次の密な出力 (設計 10 §2.2)。
/// 刻みの制御・誤差の見積もり (5 次と 3 次の組み合わせ) は Hairer の DOP853 と SciPy の実装と同じ。
/// 1 回の Step で受け入れた 1 刻みだけ進め、その刻みの中の任意の点を Interpolate で 7 次の精度で求められる。
/// </summary>
public sealed class Dop853
{
    public delegate void Rhs(double t, ReadOnlySpan<double> y, Span<double> dydt);

    private readonly Rhs _f;
    private readonly int _n;
    private readonly double[][] _k;          // 段 (16 行、密な出力の追加の段を含む)
    private readonly double[] _yOld, _fNew, _tmp, _scale;
    private readonly double[][] _dense;      // 密な出力の係数 F (7 行)
    private bool _denseReady;

    public double RelativeTolerance { get; set; } = 1e-12;
    public double AbsoluteTolerance { get; set; } = 1e-14;
    public double MaxStep { get; set; } = double.PositiveInfinity;
    /// <summary>今の独立変数と状態 (直近の受け入れた刻みの終わり)。</summary>
    public double T { get; private set; }
    public double[] Y { get; }
    /// <summary>直近の刻みの初め (密な出力の範囲は [TOld, T])。</summary>
    public double TOld { get; private set; }
    public double StepSize { get; private set; }
    public long Evaluations { get; private set; }
    public int Rejected { get; private set; }
    private double _hAbs;
    private readonly double[] _f0;

    public Dop853(int n, Rhs f, double t0, ReadOnlySpan<double> y0)
    {
        _n = n; _f = f;
        _k = new double[C.StagesExtended][];
        for (int s = 0; s < C.StagesExtended; s++) _k[s] = new double[n];
        _dense = new double[C.InterpolatorPower][];
        for (int s = 0; s < C.InterpolatorPower; s++) _dense[s] = new double[n];
        _yOld = new double[n]; _fNew = new double[n]; _tmp = new double[n]; _scale = new double[n]; _f0 = new double[n];
        Y = new double[n];
        Reset(t0, y0);
    }

    /// <summary>状態を置き直す (刻みの大きさは選び直す)。</summary>
    public void Reset(double t, ReadOnlySpan<double> y)
    {
        T = t; TOld = t; y.CopyTo(Y); y.CopyTo(_yOld);   // 刻みの前の密な出力は今の状態そのもの
        _f(T, Y, _f0); Evaluations++;
        _hAbs = InitialStep();
        _denseReady = false;
    }

    /// <summary>Hairer の初めの刻みの選び方 (SciPy の select_initial_step と同じ)。</summary>
    private double InitialStep()
    {
        double d0 = 0, d1 = 0;
        for (int i = 0; i < _n; i++)
        {
            double sc = AbsoluteTolerance + Math.Abs(Y[i]) * RelativeTolerance;
            d0 += Math.Pow(Y[i] / sc, 2); d1 += Math.Pow(_f0[i] / sc, 2);
        }
        d0 = Math.Sqrt(d0 / _n); d1 = Math.Sqrt(d1 / _n);
        double h0 = d0 < 1e-5 || d1 < 1e-5 ? 1e-6 : 0.01 * d0 / d1;
        h0 = Math.Min(h0, MaxStep);
        for (int i = 0; i < _n; i++) _tmp[i] = Y[i] + h0 * _f0[i];
        _f(T + h0, _tmp, _fNew); Evaluations++;
        double d2 = 0;
        for (int i = 0; i < _n; i++) { double sc = AbsoluteTolerance + Math.Abs(Y[i]) * RelativeTolerance; d2 += Math.Pow((_fNew[i] - _f0[i]) / sc, 2); }
        d2 = Math.Sqrt(d2 / _n) / h0;
        double h1 = d1 <= 1e-15 && d2 <= 1e-15 ? Math.Max(1e-6, h0 * 1e-3) : Math.Pow(0.01 / Math.Max(d1, d2), 1.0 / 8);
        return Math.Min(Math.Min(100 * h0, h1), MaxStep);
    }

    /// <summary>
    /// 1 刻み進める (受け入れられるまで刻みを縮めて繰り返す)。tBound を超えない。進めなければ false (刻みが小さくなり過ぎた)。
    /// </summary>
    public bool Step(double tBound = double.PositiveInfinity)
    {
        const double safety = 0.9, minFactor = 0.2, maxFactor = 10, exponent = -1.0 / 8;
        double minStep = 10 * Math.Abs(Math.BitIncrement(T) - T);
        double hAbs = Math.Clamp(_hAbs, minStep, MaxStep);
        bool rejected = false;
        while (true)
        {
            if (hAbs < minStep) return false;
            double h = hAbs, tNew = T + h;
            if (tNew > tBound) { tNew = tBound; h = tNew - T; hAbs = h; }
            // 段
            _f0.CopyTo(_k[0], 0);
            for (int s = 1; s < C.Stages; s++)
            {
                var a = C.A[s];
                for (int i = 0; i < _n; i++)
                {
                    double dy = 0;
                    for (int j = 0; j < s; j++) dy += _k[j][i] * a[j];
                    _tmp[i] = Y[i] + h * dy;
                }
                _f(T + C.C[s] * h, _tmp, _k[s]); Evaluations++;
            }
            var bw = C.A[C.Stages];
            for (int i = 0; i < _n; i++)
            {
                double dy = 0;
                for (int j = 0; j < C.Stages; j++) dy += _k[j][i] * bw[j];
                _tmp[i] = Y[i] + h * dy;
            }
            _f(tNew, _tmp, _k[C.Stages]); Evaluations++;
            // 誤差 (5 次と 3 次の組み合わせ)
            double e5 = 0, e3 = 0;
            for (int i = 0; i < _n; i++)
            {
                double sc = AbsoluteTolerance + Math.Max(Math.Abs(Y[i]), Math.Abs(_tmp[i])) * RelativeTolerance;
                double s5 = 0, s3 = 0;
                for (int j = 0; j <= C.Stages; j++) { s5 += _k[j][i] * C.E5[j]; s3 += _k[j][i] * C.E3[j]; }
                e5 += Math.Pow(s5 / sc, 2); e3 += Math.Pow(s3 / sc, 2);
            }
            double err = e5 == 0 && e3 == 0 ? 0 : h * e5 / Math.Sqrt((e5 + 0.01 * e3) * _n);
            if (err < 1)
            {
                double factor = err == 0 ? maxFactor : Math.Min(maxFactor, safety * Math.Pow(err, exponent));
                if (rejected) factor = Math.Min(1, factor);
                Y.CopyTo(_yOld, 0);
                TOld = T; T = tNew; StepSize = h;
                _tmp.CopyTo(Y, 0);
                _k[C.Stages].CopyTo(_f0, 0);
                _hAbs = hAbs * factor;
                _denseReady = false;
                return true;
            }
            hAbs *= Math.Max(minFactor, safety * Math.Pow(err, exponent));
            rejected = true; Rejected++;
        }
    }

    /// <summary>直近の刻みの中の点 t (TOld ≤ t ≤ T) の状態 (7 次の密な出力)。</summary>
    public void Interpolate(double t, Span<double> y)
    {
        if (!_denseReady) PrepareDense();
        double h = T - TOld, x = h == 0 ? 1 : (t - TOld) / h;
        for (int i = 0; i < _n; i++)
        {
            double v = 0;
            for (int s = C.InterpolatorPower - 1, c = 0; s >= 0; s--, c++)
            {
                v += _dense[s][i];
                v *= c % 2 == 0 ? x : 1 - x;
            }
            y[i] = v + _yOld[i];
        }
    }

    /// <summary>保存に要る数 (独立変数・刻み・状態・直近の刻みの初めの状態・終わりの導関数・段 K[0..12])。</summary>
    public int SavedLength => 6 + _n * (3 + C.Stages + 1);

    /// <summary>
    /// 積分の途中の状態をすべて書き出す (スナップショット、S10-T02)。読み直すと、続きの刻み・密な出力がビット単位で同じになる
    /// (密な出力の追加の段 K[13..15] は保存した段から同じ計算で作り直す)。
    /// </summary>
    public void Save(Span<double> dst)
    {
        dst[0] = T; dst[1] = TOld; dst[2] = StepSize; dst[3] = _hAbs; dst[4] = Evaluations; dst[5] = Rejected;
        int o = 6;
        Y.CopyTo(dst[o..]); o += _n;
        _yOld.CopyTo(dst[o..]); o += _n;
        _f0.CopyTo(dst[o..]); o += _n;
        for (int s = 0; s <= C.Stages; s++) { _k[s].CopyTo(dst[o..]); o += _n; }
    }

    public void Load(ReadOnlySpan<double> src)
    {
        T = src[0]; TOld = src[1]; StepSize = src[2]; _hAbs = src[3]; Evaluations = (long)src[4]; Rejected = (int)src[5];
        int o = 6;
        src.Slice(o, _n).CopyTo(Y); o += _n;
        src.Slice(o, _n).CopyTo(_yOld); o += _n;
        src.Slice(o, _n).CopyTo(_f0); o += _n;
        for (int s = 0; s <= C.Stages; s++) { src.Slice(o, _n).CopyTo(_k[s]); o += _n; }
        _denseReady = false;
    }

    private void PrepareDense()
    {
        double h = T - TOld;
        // 追加の段 (13〜15): K[0..12] は直近の刻みのもの (K[12] は終わりの導関数)
        for (int s = C.Stages + 1; s < C.StagesExtended; s++)
        {
            var a = C.A[s];
            for (int i = 0; i < _n; i++)
            {
                double dy = 0;
                for (int j = 0; j < s; j++) dy += _k[j][i] * a[j];
                _tmp[i] = _yOld[i] + h * dy;
            }
            _f(TOld + C.C[s] * h, _tmp, _k[s]); Evaluations++;
        }
        for (int i = 0; i < _n; i++)
        {
            double dy = Y[i] - _yOld[i], fOld = _k[0][i];
            _dense[0][i] = dy;
            _dense[1][i] = h * fOld - dy;
            _dense[2][i] = 2 * dy - h * (_f0[i] + fOld);
            for (int r = 0; r < C.InterpolatorPower - 3; r++)
            {
                double s = 0;
                for (int j = 0; j < C.StagesExtended; j++) s += C.D[r][j] * _k[j][i];
                _dense[3 + r][i] = h * s;
            }
        }
        _denseReady = true;
    }
}
