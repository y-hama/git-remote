namespace UniPhys.Backend;

/// <summary>描画の占有率を見て fps を決める。時刻は呼び出し側が渡す [s]。</summary>
public sealed class FrameGovernor
{
    public static readonly int[] Rates = [5, 15, 30, 60];
    private const double Patience = 1;
    private const double Smoothing = 0.2;
    private double average;
    private double? overSince;

    public int Selected { get; private set; } = 30;
    public int Current { get; private set; } = 30;
    public double Limit { get; private set; } = 0.4;
    public double Occupancy => average * Current;
    /// <summary>最も低い fps でも上限を超えている。</summary>
    public bool Overloaded => Current == Rates[0] && Occupancy > Limit;

    public void Select(int fps)
    {
        if (!Rates.Contains(fps))
            throw new ArgumentOutOfRangeException(nameof(fps));
        Selected = fps;
        Restart();
    }

    public void SetLimit(double limit)
    {
        if (!(limit is > 0 and <= 1))
            throw new ArgumentOutOfRangeException(nameof(limit));
        Limit = limit;
        Restart();
    }

    /// <summary>負荷の条件が変わった時に、選択された fps から判定し直す。</summary>
    public void Restart()
    {
        Current = Selected;
        average = 0;
        overSince = null;
    }

    public void Report(double renderSeconds, double now)
    {
        average = average == 0 ? renderSeconds : average + (renderSeconds - average) * Smoothing;
        if (Occupancy <= Limit)
        {
            overSince = null;
            return;
        }
        overSince ??= now;
        if (now - overSince < Patience || Current == Rates[0])
            return;
        Current = Rates[Array.IndexOf(Rates, Current) - 1];
        overSince = null;
    }
}
