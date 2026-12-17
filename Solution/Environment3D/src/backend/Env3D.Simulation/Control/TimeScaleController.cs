namespace Env3D.Simulation.Control;

/// <summary>
/// 時間倍率の自動調整 (設計 01 §5.3)。1 フレーム分の物理がフレーム時間を超えたら実効倍率を下げ、
/// 余裕があれば設定値まで戻す。実効倍率が設定値の 1/10 未満なら「重すぎる」警告。
/// </summary>
public sealed class TimeScaleController
{
    private double _requested = 1.0;

    public double Requested
    {
        get => _requested;
        set
        {
            if (!(value > 0) || double.IsInfinity(value)) throw new ArgumentOutOfRangeException(nameof(value));
            _requested = value;
            Effective = value;   // 設定し直したら一度設定値に戻し、重ければ Report で再び下げる
        }
    }

    public double Effective { get; private set; } = 1.0;
    public bool IsReduced => Effective < Requested;
    public bool IsTooHeavy => Effective < Requested / 10.0;

    /// <summary>倍率を下げた・戻したときに呼ばれる (UI への通知用)。</summary>
    public event Action<TimeScaleController>? Changed;

    /// <summary>1 フレームの物理にかかった実時間 cost と、使ってよい時間 budget を報告する (秒)。</summary>
    public void Report(double cost, double budget)
    {
        if (budget <= 0) return;
        double before = Effective;
        if (cost > budget)
        {
            // かかりすぎた分だけ比例で下げ、さらに 1 割の余裕をとる
            Effective = Math.Max(Requested * 1e-6, Effective * budget / cost * 0.9);
        }
        else if (IsReduced && cost < 0.5 * budget)
        {
            Effective = Math.Min(Requested, Effective * 1.1);
        }
        if (Effective != before) Changed?.Invoke(this);
    }

    public void ResetEffective() => Effective = Requested;
}
