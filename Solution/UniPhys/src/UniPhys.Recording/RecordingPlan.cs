namespace UniPhys.Recording;

/// <summary>録画の各フレームの時刻。</summary>
/// <param name="Start">録画を始めるシミュレーションの時刻 [s]。</param>
/// <param name="Duration">録画するシミュレーションの長さ [s]。</param>
/// <param name="Speed">動画の1秒の間に進む、シミュレーションの時間 [s]。</param>
public sealed record RecordingPlan(double Start, double Duration, double Speed, int Fps)
{
    /// <summary>フレームの数。動画の長さはこれを fps で割ったものになる。</summary>
    public int Frames { get; } = Math.Max(1, (int)Math.Min(int.MaxValue, Math.Round(Duration / Speed * Fps)));

    /// <summary>誤差が溜まらないよう、足し込まずに求める。</summary>
    public double TimeOf(int frame) => Start + frame * Speed / Fps;
    public double End => Start + Duration;
}
