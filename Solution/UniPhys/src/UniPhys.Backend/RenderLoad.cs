namespace UniPhys.Backend;

/// <summary>選ばれた fps と、1枚の処理時間の移動平均。負荷が高くても fps は変えず、知らせるだけにする。</summary>
public sealed class RenderLoad
{
    public static readonly int[] Rates = [5, 15, 30, 60];
    private const double Smoothing = 0.2;
    private bool measured;

    public int Fps { get; private set; } = 30;
    public double Limit { get; private set; } = 0.4;
    /// <summary>1枚あたりの時間 [s]。</summary>
    public double Compute { get; private set; }
    public double Transfer { get; private set; }
    public double Encode { get; private set; }
    /// <summary>選んだ fps で描き続けた時に、描画がデバイスを使う割合。</summary>
    public double Occupancy => (Compute + Transfer) * Fps;
    /// <summary>描画の占有率が警告の基準を超えている、または圧縮が選んだ fps に間に合わない。</summary>
    public bool Overloaded => Occupancy > Limit || Encode * Fps > 1;

    public void Select(int fps)
    {
        if (!Rates.Contains(fps))
            throw new ArgumentOutOfRangeException(nameof(fps));
        Fps = fps;
    }

    public void SetLimit(double limit)
    {
        if (!(limit is > 0 and <= 1))
            throw new ArgumentOutOfRangeException(nameof(limit));
        Limit = limit;
    }

    public void Report(double compute, double transfer, double encode)
    {
        var weight = measured ? Smoothing : 1;
        measured = true;
        Compute += (compute - Compute) * weight;
        Transfer += (transfer - Transfer) * weight;
        Encode += (encode - Encode) * weight;
    }
}
