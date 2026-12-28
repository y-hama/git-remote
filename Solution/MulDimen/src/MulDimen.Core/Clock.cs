namespace MulDimen.Core;

/// <summary>再生の時計。実際の時間 now（秒）から、図形の時刻を求める。</summary>
/// <param name="Time">実際の時間 Since の時の、図形の時刻。</param>
public sealed record Clock(bool Playing, double Rate, double Time, double Since)
{
    public const double MaxTime = 100_000, MaxRate = 4;

    public double At(double now) => Playing ? Math.Clamp(Time + (now - Since) * Rate, 0, MaxTime) : Time;

    /// <summary>今の時刻を保ったまま、指定した項目だけを変える。</summary>
    public Clock With(double now, bool? playing = null, double? rate = null, double? time = null) =>
        new(playing ?? Playing, rate ?? Rate, time ?? At(now), now);
}
